/* MeasurePro core — plain C API for the mobile apps (Swift bridging header,
 * Kotlin JNI). Everything crosses the boundary as opaque handles, flat
 * arrays and JSON strings, so the platform side needs no C++.
 *
 * Strings returned by this API are heap-allocated: free with mp_string_free.
 * No function throws; failures come back as NULL or as JSON {"ok": false}.
 * Handles are not thread-safe: use one thread per handle at a time.
 */
#ifndef MEASUREPRO_C_H
#define MEASUREPRO_C_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mp_cloud mp_cloud;
typedef struct mp_room mp_room;

/* Library version string, e.g. "0.2.0". Static; do not free. */
const char* mp_version(void);

void mp_string_free(char* s);

/* ---------------------------------------------------------------- cloud --
 * Accumulates fused depth points in the core frame (metres, Z up).
 * A voxel budget keeps memory bounded without averaging points (the solver
 * measures sensor noise from the raw scatter): at most `max_per_voxel`
 * points are kept per `voxel_m` cube, and at most `max_points` in total. */
mp_cloud* mp_cloud_create(double voxel_m, int max_per_voxel, int max_points);
void mp_cloud_destroy(mp_cloud* c);
mp_cloud* mp_cloud_clone(const mp_cloud* c);
int mp_cloud_size(const mp_cloud* c);

/* Add `n` points (xyz interleaved, core frame). Returns points accepted. */
int mp_cloud_add_points(mp_cloud* c, const float* xyz, int n);

/* Unproject one ARKit LiDAR depth frame and add it.
 *   depth          : Float32 depth map base address (metres)
 *   depth_row_bytes: bytes per row of the depth map
 *   confidence     : UInt8 ARConfidenceLevel map (0 low, 1 medium, 2 high) or NULL
 *   conf_row_bytes : bytes per row of the confidence map
 *   fx, fy, cx, cy : intrinsics ALREADY SCALED to the depth map resolution
 *   cam_to_world   : ARFrame.camera.transform, 16 floats column-major (ARKit, Y up)
 *   stride         : sample every `stride` pixels in x and y
 *   min_confidence : minimum confidence to keep (2 = high only)
 *   min_depth, max_depth : metres
 * Converts ARKit world (Y up) to the core frame (Z up): (X, -Z, Y).
 * Returns points accepted. */
int mp_cloud_add_arkit_depth(mp_cloud* c, const void* depth, size_t depth_row_bytes,
                             const uint8_t* confidence, size_t conf_row_bytes, int width,
                             int height, float fx, float fy, float cx, float cy,
                             const float* cam_to_world, int stride, int min_confidence,
                             float min_depth, float max_depth);

/* Binary save/load (little-endian float32 xyz with a small header). 0 = ok. */
int mp_cloud_save(const mp_cloud* c, const char* path);
mp_cloud* mp_cloud_load(const char* path);

/* ----------------------------------------------------------------- room -- */
typedef struct {
  int tier;                   /* 0 = A (LiDAR), 1 = B (ToF), 2 = C (no depth) */
  double required_confidence; /* e.g. 0.999; <= 0 keeps the spec default 0.99 */
  double sigma_inflation;     /* e.g. 1.0; <= 0 keeps 1.0 */
} mp_room_options;

mp_room* mp_room_create(const mp_room_options* opts);
void mp_room_destroy(mp_room* r);

/* Extract the floor plan. Returns plan JSON (schema measurepro.floorplan/1);
 * {"ok": false, "error": ...} when the scan cannot be turned into a plan. */
char* mp_room_build(mp_room* r, const mp_cloud* cloud);

/* Apply the single verification measurement to wall `wall_id`. Returns the
 * updated plan JSON. Call after a successful mp_room_build. */
char* mp_room_verify(mp_room* r, int wall_id, double measured_m, double sigma_m);

/* Export the current plan. format: 0 = JSON, 1 = SVG, 2 = DXF.
 * imperial: 0 = metric labels, 1 = feet/inches (SVG only). */
char* mp_room_export(const mp_room* r, int format, int imperial, const char* project_name);

/* Accuracy Test Mode: compare with ground truth. wall_truth_m holds one value
 * per wall id (use <= 0 for "not measured"); area/ceiling <= 0 = not measured.
 * Returns CSV (header + one row per item). */
char* mp_room_accuracy_csv(const mp_room* r, const char* space_name, const double* wall_truth_m,
                           int n_walls, double area_truth_m2, double ceiling_truth_m);

#ifdef __cplusplus
}
#endif

#endif /* MEASUREPRO_C_H */
