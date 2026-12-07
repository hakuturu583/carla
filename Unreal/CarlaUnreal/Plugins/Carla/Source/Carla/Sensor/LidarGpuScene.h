// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "Carla/Sensor/LidarQueryGeometry.h"
#include "Carla/Sensor/Sensor.h"

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "UObject/WeakObjectPtrTemplates.h"
#include "Chaos/ImplicitObject.h"
#include <util/ue-header-guard-end.h>

class ARayCastSemanticLidar;
class UPrimitiveComponent;
class AActor;

/// Triangles of one physics leaf geometry, in its local frame.
struct FLidarGpuGeometry
{
  int32 Id = INDEX_NONE;
  TArray<FVector3f> Vertices;
  TArray<uint32> Indices;
  bool bCullsBackFaces = false;
  /// Keeps the Chaos geometry (the cache key) alive.
  TRefCountPtr<const Chaos::FImplicitObject> Keep;
};

/// One placed geometry. Its index in FLidarGpuSceneFrame::Instances is the
/// InstanceID the GPU reports for a hit.
struct FLidarGpuInstance
{
  TSharedPtr<const FLidarGpuGeometry, ESPMode::ThreadSafe> Geometry;
  FMatrix LocalToWorld;
  /// Negative determinant: the transform mirrors the geometry.
  bool bMirrored = false;
  FQuat4f Rotation;
  FVector3f InvScale;
  TWeakObjectPtr<UPrimitiveComponent> Component;
  TWeakObjectPtr<AActor> Actor;
};

/// The physics query geometry of one tick: static instances (shared between
/// ticks while the static set is unchanged) followed by the dynamic ones.
struct FLidarGpuSceneFrame
{
  TSharedPtr<const TArray<FLidarGpuInstance>, ESPMode::ThreadSafe> Static;
  TArray<FLidarGpuInstance> Dynamic;
  /// Bumped whenever Static is replaced.
  uint32 StaticVersion = 0;

  int32 Num() const { return (Static.IsValid() ? Static->Num() : 0) + Dynamic.Num(); }

  const FLidarGpuInstance *Find(uint32 InstanceId) const
  {
    const int32 NumStatic = Static.IsValid() ? Static->Num() : 0;
    if (int32(InstanceId) < NumStatic)
    {
      return &(*Static)[InstanceId];
    }
    const int32 DynamicIndex = int32(InstanceId) - NumStatic;
    return Dynamic.IsValidIndex(DynamicIndex) ? &Dynamic[DynamicIndex] : nullptr;
  }
};

using FLidarGpuSceneFramePtr = TSharedPtr<const FLidarGpuSceneFrame, ESPMode::ThreadSafe>;

/// One LiDAR scan to trace on the GPU, snapshotted on the game thread.
struct FLidarGpuRayRequest
{
  TWeakObjectPtr<ARayCastSemanticLidar> Lidar;
  FSensorCaptureContext Capture;
  FVector Origin = FVector::ZeroVector;
  FVector3f AxisX = FVector3f::ZeroVector;
  FVector3f AxisY = FVector3f::ZeroVector;
  FVector3f AxisZ = FVector3f::ZeroVector;
  float StartAzimuth = 0.0f;
  float AzimuthStep = 0.0f;
  float HorizontalFov = 360.0f;
  uint32 Channels = 0u;
  uint32 PointsPerChannel = 0u;
  /// Per channel: elevation (deg), azimuth offset (deg), range (cm), azimuth divisor.
  TArray<FVector4f> ChannelData;
  double SubmitTime = 0.0;
  double DispatchTime = 0.0;
  double ReadyTime = 0.0;
};

/// The GPU result for one ray (matches FLidarGpuHit in LidarGpuTrace.usf).
struct FLidarGpuRayHit
{
  FVector3f Offset;     // hit point minus the ray origin, cm
  uint32 InstanceId;    // ~0u for a miss
  uint32 PrimitiveIndex;

  bool IsHit() const { return InstanceId != ~0u; }
};
static_assert(sizeof(FLidarGpuRayHit) == 20, "Must match FLidarGpuHit in LidarGpuTrace.usf");

/// A GPU copy of the physics scene's query geometry, traced by ray-cast
/// LiDARs with inline ray queries (ray_backend = "gpu").
///
/// The geometry is what CarlaLidarQueryGeometry collects: one BLAS
/// per unique leaf geometry, built once on the render thread, and a TLAS of
/// all static and dynamic instances rebuilt every tick. Nothing here depends
/// on the renderer drawing a view, so the scans are traced as soon as the
/// render thread reaches them and the output matches Chaos.
class CARLA_API FCarlaLidarGpuScene : public TSharedFromThis<FCarlaLidarGpuScene, ESPMode::ThreadSafe>
{
public:

  static bool IsSupported();

  /// Game thread: re-reads the movable shapes (and the static ones when their
  /// set changed) and returns this tick's instances.
  FLidarGpuSceneFramePtr Update(UWorld &World);

  /// Game thread: traces the scans against Frame on the GPU. Each scan is
  /// finished and sent from a worker thread once its result is read back.
  void Submit(FLidarGpuSceneFramePtr Frame, TArray<FLidarGpuRayRequest> &&Requests);

private:

  TSharedPtr<const FLidarGpuGeometry, ESPMode::ThreadSafe> GetOrAddGeometry(const Chaos::FImplicitObject &Concrete);

  FLidarGpuInstance MakeInstance(const CarlaLidarQueryGeometry::FLeaf &Leaf);

  CarlaLidarQueryGeometry::FCollector Collector;

  TMap<const Chaos::FImplicitObject *, TSharedPtr<const FLidarGpuGeometry, ESPMode::ThreadSafe>> Geometries;
  int32 NextGeometryId = 0;

  TSharedPtr<const TArray<FLidarGpuInstance>, ESPMode::ThreadSafe> StaticInstances;
  uint32 StaticVersion = 0;

  /// Render-thread state (BLASes, TLAS buffers).
  struct FRenderState;
  TSharedPtr<FRenderState, ESPMode::ThreadSafe> RenderState;
};
