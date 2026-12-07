// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/LidarGpuScene.h"
#include "Carla.h"
#include "Carla/Sensor/RayCastSemanticLidar.h"

#include <util/ue-header-guard-begin.h>
#include "Async/Async.h"
#include "Components/PrimitiveComponent.h"
#include "DataDrivenShaderPlatformInfo.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GlobalShader.h"
#include "RHICommandList.h"
#include "RHIGPUReadback.h"
#include "RHIUtilities.h"
#include "RayTracingGeometryInstance.h"
#include "RayTracingInstanceBufferUtil.h"
#include "RenderGraphUtils.h"
#include "RenderUtils.h"
#include "RenderingThread.h"
#include "ShaderCompilerCore.h"
#include "ShaderParameterStruct.h"
#include <util/ue-header-guard-end.h>

#include <chrono>
#include <thread>

static TAutoConsoleVariable<int32> CVarLidarGpuRayFlags(
    TEXT("carla.Lidar.Gpu.RayFlags"), 0x10,
    TEXT("Ray flags of the gpu LiDAR backend's traces (0x10 = cull back faces of single-sided physics meshes)."),
    ECVF_RenderThreadSafe);

static TAutoConsoleVariable<int32> CVarLidarGpuCullReverse(
    TEXT("carla.Lidar.Gpu.CullReverse"), 1,
    TEXT("Which triangle side counts as the front for the hardware culling of single-sided physics meshes.\n")
    TEXT("1 (default) matches Chaos: a hit is a back face when dot(RayDir, (B - A) x (C - A)) > 0 in the geometry's frame."),
    ECVF_RenderThreadSafe);

#if RHI_RAYTRACING

static constexpr uint32 LidarGpuThreadGroupSize = 64u;

class FCarlaLidarGpuTraceCS : public FGlobalShader
{
  DECLARE_GLOBAL_SHADER(FCarlaLidarGpuTraceCS)
  SHADER_USE_PARAMETER_STRUCT(FCarlaLidarGpuTraceCS, FGlobalShader)

  BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
    SHADER_PARAMETER_SRV(RaytracingAccelerationStructure, TLAS)
    SHADER_PARAMETER_SRV(Buffer<float4>, ChannelData)
    SHADER_PARAMETER_UAV(RWStructuredBuffer<FLidarGpuHit>, Output)
    SHADER_PARAMETER(FVector3f, Origin)
    SHADER_PARAMETER(FVector3f, AxisX)
    SHADER_PARAMETER(FVector3f, AxisY)
    SHADER_PARAMETER(FVector3f, AxisZ)
    SHADER_PARAMETER(float, StartAzimuth)
    SHADER_PARAMETER(float, AzimuthStep)
    SHADER_PARAMETER(float, HorizontalFov)
    SHADER_PARAMETER(uint32, NumChannels)
    SHADER_PARAMETER(uint32, PointsPerChannel)
    SHADER_PARAMETER(uint32, RayFlags)
  END_SHADER_PARAMETER_STRUCT()

  static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters &Parameters)
  {
    return IsRayTracingEnabledForProject(Parameters.Platform)
        && RHISupportsRayTracing(Parameters.Platform)
        && RHISupportsInlineRayTracing(Parameters.Platform);
  }

  static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters &Parameters, FShaderCompilerEnvironment &OutEnvironment)
  {
    FGlobalShader::ModifyCompilationEnvironment(Parameters, OutEnvironment);
    OutEnvironment.CompilerFlags.Add(CFLAG_InlineRayTracing);
    OutEnvironment.SetDefine(TEXT("LIDAR_THREADGROUP_SIZE"), LidarGpuThreadGroupSize);
  }
};
IMPLEMENT_GLOBAL_SHADER(FCarlaLidarGpuTraceCS, "/Plugin/Carla/LidarGpuTrace.usf", "LidarGpuTraceCS", SF_Compute);

#endif // RHI_RAYTRACING

struct FCarlaLidarGpuScene::FRenderState
{
#if RHI_RAYTRACING
  struct FBlas
  {
    FBufferRHIRef VertexBuffer;
    FBufferRHIRef IndexBuffer;
    FRayTracingGeometryRHIRef Geometry;
  };
  TMap<int32, FBlas> Blas;

  /// Instance groups of the static set (one per run of equal geometry).
  uint32 StaticVersion = ~0u;
  bool bStaticCullReverse = false;
  TArray<FMatrix> StaticTransforms;
  TArray<uint32> StaticUserData;
  TArray<FRayTracingGeometryInstance> StaticGroups;

  FBufferRHIRef SceneBuffer;
  uint64 SceneBufferSize = 0;
  bool bSceneBufferReadable = false;
  FBufferRHIRef ScratchBuffer;
  uint64 ScratchBufferSize = 0;
  FRWBufferStructured InstanceBuffer;
  uint32 InstanceCapacity = 0;
  FRWBufferStructured HitGroupContributionsBuffer;
#endif
};

namespace
{
  struct FInFlightScan
  {
    FLidarGpuRayRequest Request;
    FLidarGpuSceneFramePtr Frame;
    TSharedPtr<FRHIGPUBufferReadback> Readback;
    FBufferRHIRef OutputBuffer;
    uint32 NumBytes = 0u;
  };

  /// Waits for the copy off the render pipeline threads, maps it on the render
  /// thread (Lock asserts there) and finishes the scan on a worker.
  void DeliverWhenReady(TSharedPtr<FInFlightScan> Scan)
  {
    AsyncTask(ENamedThreads::AnyBackgroundHiPriTask, [Scan]()
    {
      TRACE_CPUPROFILER_EVENT_SCOPE_STR("LidarGpu Wait GPU");
      uint64 Spins = 0u;
      while (!Scan->Readback->IsReady())
      {
        // With the main viewport off (-RenderOffScreen) nothing else hands
        // queued work to the GPU while synchronous mode waits for this data.
        if (Spins % 20u == 0u)
        {
          ENQUEUE_RENDER_COMMAND(CarlaLidarGpuFlush)([](FRHICommandListImmediate &RHICmdList)
          {
            RHICmdList.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
          });
        }
        std::this_thread::sleep_for(std::chrono::microseconds(50));
        if (++Spins > 100000u)  // ~5 s
        {
          UE_LOG(LogCarla, Warning, TEXT("gpu LiDAR: readback never completed; dropping frame %llu"),
              Scan->Request.Capture.FrameIndex);
          return;
        }
      }
      Scan->Request.ReadyTime = FPlatformTime::Seconds();

      ENQUEUE_RENDER_COMMAND(CarlaLidarGpuMap)([Scan](FRHICommandListImmediate &)
      {
        TRACE_CPUPROFILER_EVENT_SCOPE_STR("LidarGpu Map");
        TArray<FLidarGpuRayHit> Hits;
        Hits.SetNumUninitialized(Scan->NumBytes / sizeof(FLidarGpuRayHit));
        const void *Data = Scan->Readback->Lock(Scan->NumBytes);
        if (Data == nullptr)
        {
          return;
        }
        FMemory::Memcpy(Hits.GetData(), Data, Scan->NumBytes);
        Scan->Readback->Unlock();
        Scan->OutputBuffer = nullptr;

        AsyncTask(ENamedThreads::AnyBackgroundHiPriTask, [Scan, Hits = MoveTemp(Hits)]()
        {
          ARayCastSemanticLidar *Lidar = Scan->Request.Lidar.Get();
          if (IsValid(Lidar))
          {
            Lidar->FinishGpuSimulation(Scan->Request, Hits, *Scan->Frame);
          }
        });
      });
    });
  }
}

bool FCarlaLidarGpuScene::IsSupported()
{
#if RHI_RAYTRACING
  return IsRayTracingEnabled() && GRHISupportsInlineRayTracing;
#else
  return false;
#endif
}

TSharedPtr<const FLidarGpuGeometry, ESPMode::ThreadSafe> FCarlaLidarGpuScene::GetOrAddGeometry(const Chaos::FImplicitObject &Concrete)
{
  if (const auto *Found = Geometries.Find(&Concrete))
  {
    return *Found;
  }
  TSharedPtr<FLidarGpuGeometry, ESPMode::ThreadSafe> Geometry = MakeShared<FLidarGpuGeometry, ESPMode::ThreadSafe>();
  Geometry->Keep = TRefCountPtr<const Chaos::FImplicitObject>(&Concrete);
  if (!CarlaLidarQueryGeometry::Triangulate(Concrete, Geometry->Vertices, Geometry->Indices) || Geometry->Indices.Num() < 3)
  {
    Geometries.Add(&Concrete, nullptr);
    return nullptr;
  }
  Geometry->Id = NextGeometryId++;
  Geometry->bCullsBackFaces = CarlaLidarQueryGeometry::CullsBackFaces(Concrete);
  Geometries.Add(&Concrete, Geometry);
  return Geometry;
}

FLidarGpuInstance FCarlaLidarGpuScene::MakeInstance(const CarlaLidarQueryGeometry::FLeaf &Leaf)
{
  FLidarGpuInstance Instance;
  Instance.Geometry = GetOrAddGeometry(*Leaf.Concrete);
  Instance.LocalToWorld = Leaf.LocalToWorld.ToMatrixWithScale();
  Instance.bMirrored = Instance.LocalToWorld.Determinant() < 0.0;
  Instance.Rotation = FQuat4f(Leaf.LocalToWorld.GetRotation());
  const FVector3f Scale(Leaf.LocalToWorld.GetScale3D());
  Instance.InvScale = FVector3f(
      FMath::IsNearlyZero(Scale.X) ? 0.0f : 1.0f / Scale.X,
      FMath::IsNearlyZero(Scale.Y) ? 0.0f : 1.0f / Scale.Y,
      FMath::IsNearlyZero(Scale.Z) ? 0.0f : 1.0f / Scale.Z);
  Instance.Component = Leaf.Component;
  Instance.Actor = Leaf.Component.IsValid() ? Leaf.Component->GetOwner() : nullptr;
  return Instance;
}

FLidarGpuSceneFramePtr FCarlaLidarGpuScene::Update(UWorld &World)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(FCarlaLidarGpuScene::Update);
  const double StartTime = FPlatformTime::Seconds();
  if (!StaticInstances.IsValid())
  {
    Collector.InvalidateStatic();
  }
  CarlaLidarQueryGeometry::FCollectResult Collected;
  Collector.Collect(World, Collected);

  // Instances sorted by geometry, so each geometry's instances get
  // consecutive InstanceIDs (one instance group per run).
  auto ByGeometry = [](const FLidarGpuInstance &A, const FLidarGpuInstance &B)
  {
    return A.Geometry->Id != B.Geometry->Id ? A.Geometry->Id < B.Geometry->Id : (!A.bMirrored && B.bMirrored);
  };

  if (Collected.bStaticChanged)
  {
    TSharedPtr<TArray<FLidarGpuInstance>, ESPMode::ThreadSafe> Static = MakeShared<TArray<FLidarGpuInstance>, ESPMode::ThreadSafe>();
    Static->Reserve(Collected.Static.Num());
    for (const CarlaLidarQueryGeometry::FLeaf &Leaf : Collected.Static)
    {
      FLidarGpuInstance Instance = MakeInstance(Leaf);
      if (Instance.Geometry.IsValid())
      {
        Static->Add(MoveTemp(Instance));
      }
    }
    Algo::StableSort(*Static, ByGeometry);
    StaticInstances = Static;
    ++StaticVersion;
    int64 Triangles = 0;
    for (const auto &Pair : Geometries)
    {
      Triangles += Pair.Value.IsValid() ? Pair.Value->Indices.Num() / 3 : 0;
    }
    int32 Mirrored = 0;
    for (const FLidarGpuInstance &Instance : *Static)
    {
      Mirrored += Instance.bMirrored ? 1 : 0;
    }
    UE_LOG(LogCarla, Log, TEXT("FCarlaLidarGpuScene: static set %d instances (%d mirrored), %d geometries, %lld triangles (%.1f ms)"),
        Static->Num(), Mirrored, Geometries.Num(), Triangles, (FPlatformTime::Seconds() - StartTime) * 1000.0);
  }

  TSharedPtr<FLidarGpuSceneFrame, ESPMode::ThreadSafe> Frame = MakeShared<FLidarGpuSceneFrame, ESPMode::ThreadSafe>();
  Frame->Static = StaticInstances;
  Frame->StaticVersion = StaticVersion;
  Frame->Dynamic.Reserve(Collected.Dynamic.Num());
  for (const CarlaLidarQueryGeometry::FLeaf &Leaf : Collected.Dynamic)
  {
    FLidarGpuInstance Instance = MakeInstance(Leaf);
    if (Instance.Geometry.IsValid())
    {
      Frame->Dynamic.Add(MoveTemp(Instance));
    }
  }
  Algo::StableSort(Frame->Dynamic, ByGeometry);
  return Frame;
}

void FCarlaLidarGpuScene::Submit(FLidarGpuSceneFramePtr Frame, TArray<FLidarGpuRayRequest> &&Requests)
{
#if RHI_RAYTRACING
  check(IsInGameThread());
  if (!Frame.IsValid() || Requests.IsEmpty())
  {
    return;
  }
  if (!RenderState.IsValid())
  {
    RenderState = MakeShared<FRenderState, ESPMode::ThreadSafe>();
  }

  ENQUEUE_RENDER_COMMAND(CarlaLidarGpuTrace)(
    [State = RenderState, Frame, Requests = MoveTemp(Requests)](FRHICommandListImmediate &RHICmdList) mutable
    {
      TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaLidarGpuTrace");
      SCOPED_DRAW_EVENT(RHICmdList, CarlaLidarGpuTrace);
      const bool bCullReverse = CVarLidarGpuCullReverse.GetValueOnRenderThread() != 0;

      // 1. One BLAS per geometry, built the first time it is referenced.
      TArray<FRayTracingGeometryBuildParams> Builds;
      auto GetBlas = [&](const FLidarGpuGeometry &Geometry) -> FRHIRayTracingGeometry *
      {
        if (FRenderState::FBlas *Found = State->Blas.Find(Geometry.Id))
        {
          return Found->Geometry.GetReference();
        }
        FRenderState::FBlas &Blas = State->Blas.Add(Geometry.Id);
        {
          const FRHIBufferCreateDesc Desc =
              FRHIBufferCreateDesc::CreateVertex<FVector3f>(TEXT("CarlaLidarGpu.Vertices"), Geometry.Vertices.Num())
              .AddUsage(EBufferUsageFlags::Static | EBufferUsageFlags::ShaderResource)
              .SetInitialState(ERHIAccess::SRVMask)
              .SetInitActionInitializer();
          TRHIBufferInitializer<FVector3f> Init = RHICmdList.CreateBufferInitializer(Desc);
          Init.WriteData(Geometry.Vertices.GetData(), Geometry.Vertices.Num() * sizeof(FVector3f));
          Blas.VertexBuffer = Init.Finalize();
        }
        {
          const FRHIBufferCreateDesc Desc =
              FRHIBufferCreateDesc::CreateIndex<uint32>(TEXT("CarlaLidarGpu.Indices"), Geometry.Indices.Num())
              .AddUsage(EBufferUsageFlags::Static | EBufferUsageFlags::ShaderResource)
              .SetInitialState(ERHIAccess::SRVMask)
              .SetInitActionInitializer();
          TRHIBufferInitializer<uint32> Init = RHICmdList.CreateBufferInitializer(Desc);
          Init.WriteData(Geometry.Indices.GetData(), Geometry.Indices.Num() * sizeof(uint32));
          Blas.IndexBuffer = Init.Finalize();
        }
        FRayTracingGeometryInitializer Initializer;
        Initializer.DebugName = FDebugName(FName(TEXT("CarlaLidarGpuBlas")), Geometry.Id);
        Initializer.IndexBuffer = Blas.IndexBuffer;
        Initializer.IndexBufferStride = sizeof(uint32);
        Initializer.GeometryType = RTGT_Triangles;
        Initializer.TotalPrimitiveCount = Geometry.Indices.Num() / 3;
        Initializer.bFastBuild = false;
        Initializer.bAllowUpdate = false;
        Initializer.bAllowCompaction = false;
        FRayTracingGeometrySegment Segment;
        Segment.VertexBuffer = Blas.VertexBuffer;
        Segment.VertexBufferElementType = VET_Float3;
        Segment.VertexBufferStride = sizeof(FVector3f);
        Segment.MaxVertices = Geometry.Vertices.Num();
        Segment.NumPrimitives = Initializer.TotalPrimitiveCount;
        Segment.bForceOpaque = true;
        Initializer.Segments.Add(Segment);
        Blas.Geometry = RHICmdList.CreateRayTracingGeometry(Initializer);
        FRayTracingGeometryBuildParams &Build = Builds.AddDefaulted_GetRef();
        Build.Geometry = Blas.Geometry;
        Build.BuildMode = EAccelerationStructureBuildMode::Build;
        return Blas.Geometry.GetReference();
      };

      // Instance groups: one per run of equal geometry, consecutive InstanceIDs.
      auto MakeGroups = [&](const TArray<FLidarGpuInstance> &Instances, uint32 BaseId,
                            TArray<FMatrix> &OutTransforms, TArray<uint32> &OutUserData, TArray<FRayTracingGeometryInstance> &OutGroups)
      {
        OutTransforms.Reset(Instances.Num());
        OutUserData.Reset(Instances.Num());
        for (int32 Index = 0; Index < Instances.Num(); ++Index)
        {
          OutUserData.Add(BaseId + Index);
        }
        OutGroups.Reset();
        TArray<TPair<int32, int32>> Runs;
        for (int32 Index = 0; Index < Instances.Num(); ++Index)
        {
          OutTransforms.Add(Instances[Index].LocalToWorld);
          if (Index == 0 || Instances[Index].Geometry != Instances[Index - 1].Geometry ||
              Instances[Index].bMirrored != Instances[Index - 1].bMirrored)
          {
            Runs.Add({Index, 0});
          }
          ++Runs.Last().Value;
        }
        for (const TPair<int32, int32> &Run : Runs)
        {
          const FLidarGpuGeometry &Geometry = *Instances[Run.Key].Geometry;
          FRayTracingGeometryInstance &Group = OutGroups.AddDefaulted_GetRef();
          Group.GeometryRHI = GetBlas(Geometry);
          Group.InstanceContributionToHitGroupIndex = 0;
          Group.Transforms = MakeArrayView(OutTransforms.GetData() + Run.Key, Run.Value);
          Group.NumTransforms = Run.Value;
          // Explicit per-instance ids (the InstanceID a hit reports).
          Group.UserData = MakeArrayView(OutUserData.GetData() + Run.Key, Run.Value);
          Group.Mask = 0xFF;
          // Chaos ignores back-face hits only on single-sided triangle meshes.
          Group.Flags = ERayTracingInstanceFlags::ForceOpaque;
          if (!Geometry.bCullsBackFaces)
          {
            Group.Flags |= ERayTracingInstanceFlags::TriangleCullDisable;
          }
          // Chaos decides the facing in the geometry's own frame; the hardware
          // flips it for mirroring instance transforms, so undo that.
          else if (bCullReverse != Instances[Run.Key].bMirrored)
          {
            Group.Flags |= ERayTracingInstanceFlags::TriangleCullReverse;
          }
        }
      };

      static const TArray<FLidarGpuInstance> NoInstances;
      if (State->StaticVersion != Frame->StaticVersion || State->bStaticCullReverse != bCullReverse)
      {
        State->bStaticCullReverse = bCullReverse;
        MakeGroups(Frame->Static.IsValid() ? *Frame->Static : NoInstances, 0u, State->StaticTransforms, State->StaticUserData, State->StaticGroups);
        State->StaticVersion = Frame->StaticVersion;
      }
      TArray<FMatrix> DynamicTransforms;
      TArray<uint32> DynamicUserData;
      TArray<FRayTracingGeometryInstance> DynamicGroups;
      const uint32 NumStatic = Frame->Static.IsValid() ? Frame->Static->Num() : 0u;
      MakeGroups(Frame->Dynamic, NumStatic, DynamicTransforms, DynamicUserData, DynamicGroups);

      if (!Builds.IsEmpty())
      {
        TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaLidarGpu BuildBlas");
        RHICmdList.BuildAccelerationStructures(Builds);
        UE_LOG(LogCarla, Log, TEXT("FCarlaLidarGpuScene: built %d BLAS (%d total)"), Builds.Num(), State->Blas.Num());
      }

      // 2. TLAS of all instances.
      TArray<FRayTracingGeometryInstance> Groups;
      Groups.Reserve(State->StaticGroups.Num() + DynamicGroups.Num());
      Groups.Append(State->StaticGroups);
      Groups.Append(DynamicGroups);

      FRayTracingInstanceBufferBuilder InstanceBuilder;
      InstanceBuilder.Init(Groups, FVector::ZeroVector);
      const uint32 NumInstances = InstanceBuilder.GetMaxNumInstances();

      FRayTracingSceneRHIRef Scene;
      FShaderResourceViewRHIRef SceneSRV;
      if (NumInstances > 0u)
      {
        TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaLidarGpu BuildTlas");
        FRayTracingSceneInitializer SceneInitializer;
        SceneInitializer.DebugName = FName(TEXT("CarlaLidarGpuTlas"));
        SceneInitializer.MaxNumInstances = NumInstances;
        SceneInitializer.BuildFlags = ERayTracingAccelerationStructureFlags::FastTrace;
        Scene = RHICreateRayTracingScene(MoveTemp(SceneInitializer));
        const FRayTracingAccelerationStructureSize Size = RHICalcRayTracingSceneSize(Scene->GetInitializer());

        if (!State->SceneBuffer.IsValid() || State->SceneBufferSize < Size.ResultSize)
        {
          State->SceneBufferSize = Size.ResultSize + Size.ResultSize / 4;
          const FRHIBufferCreateDesc Desc =
              FRHIBufferCreateDesc::Create(TEXT("CarlaLidarGpu.Tlas"), State->SceneBufferSize, 0, EBufferUsageFlags::AccelerationStructure)
              .SetInitialState(ERHIAccess::BVHWrite);
          State->SceneBuffer = RHICmdList.CreateBuffer(Desc);
          State->bSceneBufferReadable = false;
        }
        else if (State->bSceneBufferReadable)
        {
          RHICmdList.Transition(FRHITransitionInfo(State->SceneBuffer, ERHIAccess::BVHRead, ERHIAccess::BVHWrite));
          State->bSceneBufferReadable = false;
        }
        if (!State->ScratchBuffer.IsValid() || State->ScratchBufferSize < Size.BuildScratchSize)
        {
          State->ScratchBufferSize = Size.BuildScratchSize + Size.BuildScratchSize / 4;
          const FRHIBufferCreateDesc Desc =
              FRHIBufferCreateDesc::Create(TEXT("CarlaLidarGpu.TlasScratch"), State->ScratchBufferSize, GRHIRayTracingScratchBufferAlignment,
                                           EBufferUsageFlags::StructuredBuffer | EBufferUsageFlags::RayTracingScratch)
              .SetInitialState(ERHIAccess::UAVCompute);
          State->ScratchBuffer = RHICmdList.CreateBuffer(Desc);
        }
        const bool bSeparateHitGroups = GRHIGlobals.RayTracing.RequiresSeparateHitGroupContributionsBuffer;
        if (State->InstanceCapacity < NumInstances)
        {
          State->InstanceCapacity = NumInstances + NumInstances / 4;
          State->InstanceBuffer.Initialize(RHICmdList, TEXT("CarlaLidarGpu.Instances"), GRHIRayTracingInstanceDescriptorSize, State->InstanceCapacity);
          if (bSeparateHitGroups)
          {
            State->HitGroupContributionsBuffer.Initialize(RHICmdList, TEXT("CarlaLidarGpu.HitGroups"), 4, State->InstanceCapacity);
          }
        }

        InstanceBuilder.FillRayTracingInstanceUploadBuffer(RHICmdList);
        InstanceBuilder.FillAccelerationStructureAddressesBuffer(RHICmdList);
        InstanceBuilder.BuildRayTracingInstanceBuffer(
            RHICmdList,
            nullptr,
            nullptr,
            nullptr,
            State->InstanceBuffer.UAV,
            bSeparateHitGroups ? State->HitGroupContributionsBuffer.UAV.GetReference() : nullptr,
            NumInstances,
            nullptr,
            false,
            nullptr,
            0,
            nullptr);

        FRayTracingSceneBuildParams BuildParams;
        BuildParams.Scene = Scene;
        BuildParams.ScratchBuffer = State->ScratchBuffer;
        BuildParams.ScratchBufferOffset = 0;
        BuildParams.InstanceBuffer = State->InstanceBuffer.Buffer;
        BuildParams.InstanceBufferOffset = 0;
        if (bSeparateHitGroups)
        {
          BuildParams.HitGroupContributionsBuffer = State->HitGroupContributionsBuffer.Buffer;
          BuildParams.HitGroupContributionsBufferOffset = 0;
        }
        BuildParams.ReferencedGeometries = InstanceBuilder.GetReferencedGeometries();
        BuildParams.NumInstances = NumInstances;
        RHICmdList.BindAccelerationStructureMemory(Scene, State->SceneBuffer, 0);
        RHICmdList.BuildAccelerationStructure(BuildParams);
        RHICmdList.Transition(FRHITransitionInfo(State->SceneBuffer, ERHIAccess::BVHWrite, ERHIAccess::BVHRead));
        State->bSceneBufferReadable = true;
        SceneSRV = RHICmdList.CreateShaderResourceView(FShaderResourceViewInitializer(State->SceneBuffer, Scene, 0));
      }

      // 3. One dispatch per scan, read back asynchronously.
      TShaderMapRef<FCarlaLidarGpuTraceCS> ComputeShader(GetGlobalShaderMap(GMaxRHIFeatureLevel));
      // RAY_FLAG_CULL_BACK_FACING_TRIANGLES (per-instance TriangleCullDisable opts out).
      const uint32 RayFlags = uint32(CVarLidarGpuRayFlags.GetValueOnRenderThread());
      for (FLidarGpuRayRequest &Request : Requests)
      {
        const uint32 NumRays = Request.Channels * Request.PointsPerChannel;
        if (NumRays == 0u || Request.ChannelData.Num() != int32(Request.Channels))
        {
          continue;
        }
        TSharedPtr<FInFlightScan> Scan = MakeShared<FInFlightScan>();
        Scan->NumBytes = NumRays * sizeof(FLidarGpuRayHit);
        {
          const FRHIBufferCreateDesc Desc =
              FRHIBufferCreateDesc::CreateStructured<FLidarGpuRayHit>(TEXT("CarlaLidarGpu.Output"), NumRays)
              .AddUsage(EBufferUsageFlags::UnorderedAccess | EBufferUsageFlags::SourceCopy)
              .SetInitialState(ERHIAccess::UAVCompute);
          Scan->OutputBuffer = RHICmdList.CreateBuffer(Desc);
        }
        FUnorderedAccessViewRHIRef OutputUAV = RHICmdList.CreateUnorderedAccessView(
            Scan->OutputBuffer, FRHIViewDesc::CreateBufferUAV().SetTypeFromBuffer(Scan->OutputBuffer));

        if (SceneSRV.IsValid())
        {
          FBufferRHIRef ChannelBuffer;
          {
            const FRHIBufferCreateDesc Desc =
                FRHIBufferCreateDesc::CreateVertex<FVector4f>(TEXT("CarlaLidarGpu.Channels"), Request.Channels)
                .AddUsage(EBufferUsageFlags::ShaderResource | EBufferUsageFlags::Volatile)
                .SetInitialState(ERHIAccess::SRVCompute)
                .SetInitActionInitializer();
            TRHIBufferInitializer<FVector4f> Init = RHICmdList.CreateBufferInitializer(Desc);
            Init.WriteData(Request.ChannelData.GetData(), Request.ChannelData.Num() * sizeof(FVector4f));
            ChannelBuffer = Init.Finalize();
          }
          FShaderResourceViewRHIRef ChannelSRV = RHICmdList.CreateShaderResourceView(
              ChannelBuffer, FRHIViewDesc::CreateBufferSRV().SetType(FRHIViewDesc::EBufferType::Typed).SetFormat(PF_A32B32G32R32F));

          FCarlaLidarGpuTraceCS::FParameters Parameters;
          Parameters.TLAS = SceneSRV;
          Parameters.ChannelData = ChannelSRV;
          Parameters.Output = OutputUAV;
          Parameters.Origin = FVector3f(Request.Origin);
          Parameters.AxisX = Request.AxisX;
          Parameters.AxisY = Request.AxisY;
          Parameters.AxisZ = Request.AxisZ;
          Parameters.StartAzimuth = Request.StartAzimuth;
          Parameters.AzimuthStep = Request.AzimuthStep;
          Parameters.HorizontalFov = Request.HorizontalFov;
          Parameters.NumChannels = Request.Channels;
          Parameters.PointsPerChannel = Request.PointsPerChannel;
          Parameters.RayFlags = RayFlags;
          FComputeShaderUtils::Dispatch(RHICmdList, ComputeShader, Parameters,
              FComputeShaderUtils::GetGroupCount(NumRays, LidarGpuThreadGroupSize));
        }
        else
        {
          // Empty scene: every ray misses.
          RHICmdList.ClearUAVUint(OutputUAV, FUintVector4(~0u, ~0u, ~0u, ~0u));
        }

        RHICmdList.Transition(FRHITransitionInfo(Scan->OutputBuffer, ERHIAccess::UAVCompute, ERHIAccess::CopySrc));
        Scan->Readback = MakeShared<FRHIGPUBufferReadback>(TEXT("CarlaLidarGpu.Readback"));
        Scan->Readback->EnqueueCopy(RHICmdList, Scan->OutputBuffer, Scan->NumBytes);
        Scan->Request = MoveTemp(Request);
        Scan->Request.DispatchTime = FPlatformTime::Seconds();
        Scan->Frame = Frame;
        DeliverWhenReady(Scan);
      }
      RHICmdList.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
    });
#endif // RHI_RAYTRACING
}
