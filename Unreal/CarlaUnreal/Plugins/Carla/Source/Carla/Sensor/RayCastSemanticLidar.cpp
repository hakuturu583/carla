// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/RayCastSemanticLidar.h"
#include "Carla/Sensor/CarlaEmbreeScene.h"
#include "Carla.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Carla/Game/Tagger.h"
#include "Carla/Sensor/CarlaLidarSubsystem.h"

#include <util/disable-ue4-macros.h>
#include "carla/geom/Math.h"
#include "carla/ros2/ROS2.h"
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "DrawDebugHelpers.h"
#include "Engine/CollisionProfile.h"
#include "Kismet/KismetMathLibrary.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
#include "Async/ParallelFor.h"
#include <util/ue-header-guard-end.h>
#include "Landscape.h"

#include <atomic>
#include <cmath>

namespace crp = carla::rpc;

FActorDefinition ARayCastSemanticLidar::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeLidarDefinition(TEXT("ray_cast_semantic"));
}

ARayCastSemanticLidar::ARayCastSemanticLidar(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
}

void ARayCastSemanticLidar::BeginPlay()
{
  Super::BeginPlay();
  if (UCarlaLidarSubsystem* LidarSubsystem = GetWorld()->GetSubsystem<UCarlaLidarSubsystem>())
  {
    LidarSubsystem->RegisterLidar(this);
  }
}

void ARayCastSemanticLidar::EndPlay(EEndPlayReason::Type EndPlayReason)
{
  if (UCarlaLidarSubsystem* LidarSubsystem = GetWorld()->GetSubsystem<UCarlaLidarSubsystem>())
  {
    LidarSubsystem->UnregisterLidar(this);
  }
  Super::EndPlay(EndPlayReason);
}

void ARayCastSemanticLidar::Set(const FActorDescription &ActorDescription)
{
  Super::Set(ActorDescription);
  FLidarDescription LidarDescription;
  UActorBlueprintFunctionLibrary::SetLidar(ActorDescription, LidarDescription);
  Set(LidarDescription);
}

void ARayCastSemanticLidar::Set(const FLidarDescription &LidarDescription)
{
  Description = LidarDescription;
  SemanticLidarData = FSemanticLidarData(Description.Channels);
  CreateLasers();
  PointsPerChannel.resize(Description.Channels);
}

void ARayCastSemanticLidar::CreateLasers()
{
  const auto NumberOfLasers = Description.Channels;
  check(NumberOfLasers > 0u);
  const float DeltaAngle = NumberOfLasers == 1u ? 0.f :
    (Description.UpperFovLimit - Description.LowerFovLimit) /
    static_cast<float>(NumberOfLasers - 1);
  LaserAngles.Empty(NumberOfLasers);
  if (Description.ChannelElevations.Num() == int32(NumberOfLasers))
  {
    LaserAngles = Description.ChannelElevations;
    return;
  }
  for(auto i = 0u; i < NumberOfLasers; ++i)
  {
    const float VerticalAngle =
        Description.UpperFovLimit - static_cast<float>(i) * DeltaAngle;
    LaserAngles.Emplace(VerticalAngle);
  }
}

void ARayCastSemanticLidar::ApplyCaptureOverride(FAsyncDataStream &DataStream) const
{
  if (CaptureOverride.IsSet())
  {
    DataStream.SetFrameNumber(CaptureOverride->FrameIndex);
    DataStream.SetTimestamp(CaptureOverride->Timestamp);
    DataStream.SetTransform(CaptureOverride->Transform);
  }
}

void ARayCastSemanticLidar::SendData(const float DeltaTime)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ARayCastSemanticLidar::SendData);
  auto DataStream = GetDataStream(*this);
  ApplyCaptureOverride(DataStream);
  auto SensorTransform = DataStream.GetSensorTransform();
  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("Send Stream");
    DataStream.SerializeAndSend(*this, SemanticLidarData, DataStream.PopBufferFromPool());
  }
  // ROS2
  #if defined(WITH_ROS2)
  auto ROS2 = carla::ros2::ROS2::GetInstance();
  if (ROS2->IsEnabled())
  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("ROS2 Send");
    auto StreamId = carla::streaming::detail::token_type(GetToken()).get_stream_id();
    AActor* ParentActor = GetAttachParentActor();
    if (CaptureOverride.IsSet())
    {
      ROS2->ProcessDataFromSemanticLidar(DataStream.GetSensorType(), StreamId, CaptureOverride->RelativeTransform, SemanticLidarData, this);
    }
    else if (ParentActor)
    {
      FTransform LocalTransformRelativeToParent = GetActorTransform().GetRelativeTransform(ParentActor->GetActorTransform());
      ROS2->ProcessDataFromSemanticLidar(DataStream.GetSensorType(), StreamId, LocalTransformRelativeToParent, SemanticLidarData, this);
    }
    else
    {
      ROS2->ProcessDataFromSemanticLidar(DataStream.GetSensorType(), StreamId, SensorTransform, SemanticLidarData, this);
    }
  }
  #endif
}

void ARayCastSemanticLidar::SimulateLidar(const float DeltaTime, bool bLockPhysics)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ARayCastSemanticLidar::SimulateLidar);
  const uint32 ChannelCount = Description.Channels;
  const uint32 PointsToScanWithOneLaser = GetPointsToScanWithOneLaser(DeltaTime);

  if (PointsToScanWithOneLaser <= 0)
  {
    UE_LOG(
        LogCarla,
        Warning,
        TEXT("%s: no points requested this frame, try increasing the number of points per second."),
        *GetName());
    return;
  }

  check(ChannelCount == LaserAngles.Num());

  const float CurrentHorizontalAngle = carla::geom::Math::ToDegrees(
      SemanticLidarData.GetHorizontalAngle());
  const float AngleDistanceOfTick = Description.RotationFrequency * Description.HorizontalFov
      * DeltaTime;
  const float AngleDistanceOfLaserMeasure = AngleDistanceOfTick / PointsToScanWithOneLaser;
  const float HalfHorizontalFov = Description.HorizontalFov / 2;

  ResetDetections(ChannelCount, PointsToScanWithOneLaser);
  PreprocessRays(ChannelCount, PointsToScanWithOneLaser);
  ApplyChannelFiringPattern(ChannelCount, PointsToScanWithOneLaser);

  const FTransform ActorTransform = GetTransform();
  const FTransform InverseSensorTransform = ActorTransform.Inverse();
  const FVector LidarBodyLocation = ActorTransform.GetLocation();
  const FRotator LidarBodyRotation = ActorTransform.Rotator();

  auto RunChannelRaycasts = [&]()
  {
    TRACE_CPUPROFILER_EVENT_SCOPE(ParallelFor);
    ParallelFor(ChannelCount, [&](int32 idxChannel) {
      TRACE_CPUPROFILER_EVENT_SCOPE(ParallelForTask);

      TraceChannel(idxChannel, PointsToScanWithOneLaser,
          [&](uint32 idxPtsOneLaser)
          {
            return std::fmod(CurrentHorizontalAngle + AngleDistanceOfLaserMeasure
                * idxPtsOneLaser, Description.HorizontalFov) - HalfHorizontalFov
                + GetChannelAzimuthOffset(idxChannel);
          },
          InverseSensorTransform, LidarBodyLocation, LidarBodyRotation);
    });
  };

  if (bLockPhysics)
  {
    auto LockedPhysObject = FPhysicsObjectExternalInterface::LockRead(GetWorld()->GetPhysicsScene());
    RunChannelRaycasts();
    LockedPhysObject.Release();
  }
  else
  {
    RunChannelRaycasts();
  }

  ComputeAndSaveDetections(ActorTransform);

  AdvanceHorizontalAngle(DeltaTime);
}

void ARayCastSemanticLidar::SkipSimulation(const float DeltaTime)
{
  // Keep the scan phase a simulated tick would have reached, so a late
  // listener sees the same azimuths.
  if (GetPointsToScanWithOneLaser(DeltaTime) > 0)
  {
    AdvanceHorizontalAngle(DeltaTime);
  }
}

bool ARayCastSemanticLidar::MakeGpuRayRequest(const float DeltaTime, FLidarGpuRayRequest &OutRequest)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ARayCastSemanticLidar::MakeGpuRayRequest);
  check(IsInGameThread());
  const uint32 PointsToScanWithOneLaser = GetPointsToScanWithOneLaser(DeltaTime);
  if (PointsToScanWithOneLaser <= 0)
  {
    return false;
  }

  const FTransform ActorTransform = GetTransform();
  const float AngleDistanceOfTick = Description.RotationFrequency * Description.HorizontalFov * DeltaTime;

  OutRequest.Lidar = this;
  OutRequest.Capture = MakeCaptureContext(*this);
  OutRequest.Origin = ActorTransform.GetLocation();
  // Same body rotation ComputeLaserEnd composes the laser rotation with.
  const FQuat BodyRotation = ActorTransform.Rotator().Quaternion();
  OutRequest.AxisX = FVector3f(BodyRotation.GetAxisX());
  OutRequest.AxisY = FVector3f(BodyRotation.GetAxisY());
  OutRequest.AxisZ = FVector3f(BodyRotation.GetAxisZ());
  OutRequest.StartAzimuth = carla::geom::Math::ToDegrees(SemanticLidarData.GetHorizontalAngle());
  OutRequest.AzimuthStep = AngleDistanceOfTick / PointsToScanWithOneLaser;
  OutRequest.HorizontalFov = Description.HorizontalFov;
  OutRequest.Channels = Description.Channels;
  OutRequest.PointsPerChannel = PointsToScanWithOneLaser;
  OutRequest.ChannelData.SetNumUninitialized(Description.Channels);
  for (uint32 Channel = 0u; Channel < Description.Channels; ++Channel)
  {
    OutRequest.ChannelData[Channel] = FVector4f(LaserAngles[Channel], GetChannelAzimuthOffset(Channel),
                                                GetChannelRange(Channel), float(GetChannelAzimuthDivisor(Channel)));
  }
  OutRequest.SubmitTime = FPlatformTime::Seconds();

  AdvanceHorizontalAngle(DeltaTime);
  return true;
}

void ARayCastSemanticLidar::FinishGpuSimulation(const FLidarGpuRayRequest &Request, TConstArrayView<FLidarGpuRayHit> Hits,
                                                const FLidarGpuSceneFrame &Frame)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ARayCastSemanticLidar::FinishGpuSimulation);
  FScopeLock Lock(&GpuFinishLock);

  const uint32 ChannelCount = Request.Channels;
  const uint32 PointsPerLaser = Request.PointsPerChannel;
  if (ChannelCount != Description.Channels || Hits.Num() != static_cast<int32>(ChannelCount * PointsPerLaser))
  {
    return;
  }

  // Same random sequence as the CPU path of that frame: ray drop-off first,
  // then per-detection noise and intensity drop-off.
  SeedRandomEngineForFrame(Request.Capture.FrameIndex);
  ResetDetections(ChannelCount, PointsPerLaser);
  PreprocessRays(ChannelCount, PointsPerLaser);
  ApplyChannelFiringPattern(ChannelCount, PointsPerLaser);

  const FTransform &SensorTransform = Request.Capture.Transform;
  const FTransform InverseSensorTransform = SensorTransform.Inverse();
  const FVector SensorLocation = Request.Origin;

  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("GpuHitsToDetections");
    ParallelFor(ChannelCount, [&](int32 Channel)
    {
      const std::vector<bool> &ChannelPreprocessCondition = RayPreprocessCondition[Channel];
      for (uint32 Point = 0u; Point < PointsPerLaser; ++Point)
      {
        const FLidarGpuRayHit &Hit = Hits[Channel * PointsPerLaser + Point];
        if (!Hit.IsHit() || !ChannelPreprocessCondition[Point])
        {
          continue;
        }
        const FLidarGpuInstance *Instance = Frame.Find(Hit.InstanceId);
        if (Instance == nullptr)
        {
          continue;
        }
        const FVector Dir = FVector(Hit.Offset).GetSafeNormal();
        // Geometric normal of the hit triangle, as Chaos reports it.
        FVector Normal = -Dir;
        const FLidarGpuGeometry &Geometry = *Instance->Geometry;
        const int32 First = int32(Hit.PrimitiveIndex) * 3;
        if (First + 2 < Geometry.Indices.Num())
        {
          const FVector3f &A = Geometry.Vertices[Geometry.Indices[First]];
          const FVector3f &B = Geometry.Vertices[Geometry.Indices[First + 1]];
          const FVector3f &C = Geometry.Vertices[Geometry.Indices[First + 2]];
          const FVector3f LocalNormal = FVector3f::CrossProduct(B - A, C - A);
          Normal = FVector(Instance->Rotation.RotateVector(LocalNormal * Instance->InvScale)).GetSafeNormal();
          if (FVector::DotProduct(Normal, Dir) > 0.0)
          {
            Normal = -Normal;
          }
        }
        FHitResult HitResult;
        HitResult.bBlockingHit = true;
        HitResult.ImpactPoint = SensorLocation + FVector(Hit.Offset);
        HitResult.Location = HitResult.ImpactPoint;
        HitResult.Distance = Hit.Offset.Length();
        HitResult.ImpactNormal = Normal;
        HitResult.Normal = Normal;
        HitResult.Component = Instance->Component;
        HitResult.HitObjectHandle = FActorInstanceHandle(Instance->Actor.Get());
        WriteDetectionAsync(Channel, HitResult, InverseSensorTransform, SensorLocation);
      }
    });
  }

  ComputeAndSaveDetections(SensorTransform);

  CaptureOverride = Request.Capture;
  SendData(0.0f);
  CaptureOverride.Reset();

  // Profiling: submit -> dispatch (render thread reached the scan), dispatch
  // -> readback ready (BLAS/TLAS build, trace, copy), ready -> sent.
  static std::atomic<uint64> Count{0u};
  static std::atomic<uint64> ToDispatchMicros{0u};
  static std::atomic<uint64> ToReadyMicros{0u};
  static std::atomic<uint64> ToSentMicros{0u};
  const double Now = FPlatformTime::Seconds();
  ToDispatchMicros += static_cast<uint64>((Request.DispatchTime - Request.SubmitTime) * 1e6);
  ToReadyMicros += static_cast<uint64>((Request.ReadyTime - Request.DispatchTime) * 1e6);
  ToSentMicros += static_cast<uint64>((Now - Request.ReadyTime) * 1e6);
  if (++Count % 200u == 0u)
  {
    UE_LOG(LogCarla, Log, TEXT("gpu LiDAR: %llu scans, mean ms: submit->dispatch %.2f, dispatch->ready %.2f, ready->sent %.2f (%u rays)"),
        Count.load(), ToDispatchMicros.exchange(0u) / 200e3, ToReadyMicros.exchange(0u) / 200e3,
        ToSentMicros.exchange(0u) / 200e3, ChannelCount * PointsPerLaser);
  }
}

uint32 ARayCastSemanticLidar::GetPointsToScanWithOneLaser(const float DeltaTime) const
{
  return FMath::RoundHalfFromZero(
      Description.PointsPerSecond * DeltaTime / float(Description.Channels));
}

void ARayCastSemanticLidar::AdvanceHorizontalAngle(const float DeltaTime)
{
  const float CurrentHorizontalAngle = carla::geom::Math::ToDegrees(
      SemanticLidarData.GetHorizontalAngle());
  const float AngleDistanceOfTick = Description.RotationFrequency * Description.HorizontalFov
      * DeltaTime;
  const float HorizontalAngle = carla::geom::Math::ToRadians(
      std::fmod(CurrentHorizontalAngle + AngleDistanceOfTick, Description.HorizontalFov));
  SemanticLidarData.SetHorizontalAngle(HorizontalAngle);
}

void ARayCastSemanticLidar::PreprocessRays(uint32_t Channels, uint32_t MaxPointsPerChannel) {
  RayPreprocessCondition.resize(Channels);

  for (auto& conds : RayPreprocessCondition) {
    conds.clear();
    conds.resize(MaxPointsPerChannel);
    std::fill(conds.begin(), conds.end(), true);
  }
}

void ARayCastSemanticLidar::ResetDetections(uint32_t Channels, uint32_t MaxPointsPerChannel) {
  ResetChannelDetections(SemanticDetections, Channels, MaxPointsPerChannel);
}

void ARayCastSemanticLidar::WriteDetectionAsync(uint32_t Channel, const FHitResult& HitInfo, const FTransform& InverseSensorTransform, const FVector& SensorLocation) {
  DEBUG_ASSERT(GetChannelCount() > Channel);
  FSemanticDetection& Detection = SemanticDetections[Channel].emplace_back();
  ComputeRawDetection(HitInfo, InverseSensorTransform, SensorLocation, Detection);
}

void ARayCastSemanticLidar::ComputeAndSaveDetections(const FTransform& SensorTransform)
{
  TRACE_CPUPROFILER_EVENT_SCOPE_STR(__FUNCTION__);

  for (auto idxChannel = 0u; idxChannel < Description.Channels; ++idxChannel)
  {
    PointsPerChannel[idxChannel] = SemanticDetections[idxChannel].size();
  }

  SemanticLidarData.ResetMemory(PointsPerChannel);
  for (auto idxChannel = 0u; idxChannel < Description.Channels; ++idxChannel)
  {
    SemanticLidarData.WritePointsSync(SemanticDetections[idxChannel]);
  }
  SemanticLidarData.WriteChannelCount(PointsPerChannel);
}

void ARayCastSemanticLidar::ComputeRawDetection(const FHitResult& HitInfo, const FTransform& InverseSensorTransform, const FVector& SensorLocation, FSemanticDetection& Detection) const
{
    static const uint32_t TerrainTag = static_cast<uint32_t>(ATagger::GetTagFromString("Terrain"));

    const FVector HitPoint = HitInfo.ImpactPoint;
    Detection.point = InverseSensorTransform.TransformPosition(HitPoint);

    const FVector VecInc = - (HitPoint - SensorLocation).GetSafeNormal();
    Detection.cos_inc_angle = FVector::DotProduct(VecInc, HitInfo.ImpactNormal);

    const FActorRegistry &Registry = GetEpisode().GetActorRegistry();

    const AActor* actor = HitInfo.GetActor();
    Detection.object_idx = 0;
    Detection.object_tag = static_cast<uint32_t>(crp::CityObjectLabel::None);

    // Given that landscapes do not have tags for now, assign it here if the
    // actor is a landscape, otherwise get the component tag.
    // GetTagOfTaggedComponent tolerates untagged components (World Partition
    // streams in HLOD/proxy geometry that never went through ATagger) by
    // falling back to the stencil value, where reading ComponentTags[0]
    // directly asserts on an empty array.
    if (actor != nullptr && actor->IsA<ALandscape>())
    {
      Detection.object_tag = TerrainTag;
    }
    else if (HitInfo.Component.IsValid())
    {
      Detection.object_tag = static_cast<uint32_t>(ATagger::GetTagOfTaggedComponent(*HitInfo.Component));
    }

    if (actor != nullptr)
    {
      const FCarlaActor* view = Registry.FindCarlaActor(actor);
      if (view != nullptr)
      {
        // On a Multi-GPU secondary, the id the primary's clients know.
        Detection.object_idx = view->GetPrimaryActorId();
      }
    }
    else
    {
      UE_LOG(LogCarla, Warning, TEXT("Actor not valid %p!!!!"), actor);
    }
}


void ARayCastSemanticLidar::ApplyChannelFiringPattern(uint32 Channels, uint32 PointsPerChannel)
{
  if (Description.ChannelAzimuthDivisors.IsEmpty())
  {
    return;
  }
  for (uint32 Channel = 0u; Channel < Channels; ++Channel)
  {
    const uint32 Divisor = GetChannelAzimuthDivisor(Channel);
    if (Divisor <= 1u)
    {
      continue;
    }
    std::vector<bool> &Condition = RayPreprocessCondition[Channel];
    for (uint32 Point = 0u; Point < PointsPerChannel; ++Point)
    {
      if (Point % Divisor != 0u)
      {
        Condition[Point] = false;
      }
    }
  }
}

FVector ARayCastSemanticLidar::ComputeLaserEnd(const float VerticalAngle, const float HorizontalAngle,
                                               const FVector& LidarBodyLocation, const FRotator& LidarBodyRotation, float Range) const
{
  FRotator LaserRotation(VerticalAngle, HorizontalAngle, 0);  // float InPitch, float InYaw, float InRoll
  FRotator ResultRotation = UKismetMathLibrary::ComposeRotators(
    LaserRotation,
    LidarBodyRotation
  );
  return Range * UKismetMathLibrary::GetForwardVector(ResultRotation) + LidarBodyLocation;
}

bool ARayCastSemanticLidar::ShootLaser(const float VerticalAngle, const float HorizontalAngle, FHitResult& HitResult, FCollisionQueryParams& TraceParams,
                                       const FVector& LidarBodyLocation, const FRotator& LidarBodyRotation, float Range) const
{
  TRACE_CPUPROFILER_EVENT_SCOPE_STR(__FUNCTION__);

  const FVector EndTrace = ComputeLaserEnd(VerticalAngle, HorizontalAngle, LidarBodyLocation, LidarBodyRotation, Range);

  if (EmbreeScene != nullptr)
  {
    return EmbreeScene->Raycast(LidarBodyLocation, EndTrace, HitResult);
  }

  return GetWorld()->ParallelLineTraceSingleByChannel(
    HitResult,
    LidarBodyLocation,
    EndTrace,
    ECC_GameTraceChannel2,
    TraceParams,
    FCollisionResponseParams::DefaultResponseParam
  );
}

void ARayCastSemanticLidar::GetMirrorState(carla::multigpu::SensorState &State) const
{
  State.lidar_horizontal_angle = SemanticLidarData.GetHorizontalAngle();
}

void ARayCastSemanticLidar::SetMirrorState(const carla::multigpu::SensorState &State)
{
  if (State.lidar_horizontal_angle)
  {
    SemanticLidarData.SetHorizontalAngle(*State.lidar_horizontal_angle);
  }
}
