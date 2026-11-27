#ifndef CARP_AVBD_WGPU_H
#define CARP_AVBD_WGPU_H

#include "wgpu_render_helpers.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* =============================================================================
   Flat 16-Byte Aligned GPU SoA Layout (Matches `avbd_wgsl.carp` 1:1!)
   Body Stride = 6 * vec4<f32> (96 bytes):
     [0] pos_invm   : (x, y, z, inv_mass)
     [1] rot_q      : (qx, qy, qz, qw)
     [2] vel_invi   : (vx, vy, vz, inv_inertia)
     [3] omg_rad    : (wx, wy, wz, collider_radius)
     [4] mat_props  : (friction, restitution, lin_damp, ang_damp)
     [5] force_ext  : (fx, fy, fz, shape_kind: 0=Sphere, 1=BoxHalfExtInForce?) -> force reset per step!

   Constraint Stride = 5 * vec4<f32> (80 bytes):
     [0] hdr        : (bitcast_f32(kind), bitcast_f32(body_a), bitcast_f32(body_b), rest_len)
     [1] anc_a_k    : (ax, ay, az, kappa)
     [2] anc_b_kmax : (bx, by, bz, kappa_max)
     [3] nrm_mu     : (nx, ny, nz, friction)
     [4] lambdas    : (lambda_n, lambda_tx, lambda_ty, lambda_tz)
   ============================================================================= */

#define AVBD_GPU_BODY_VEC4S  6u
#define AVBD_GPU_CONS_VEC4S  5u
#define AVBD_GPU_UNI_BYTES   64u

enum AvbdGpuPass {
    AVBD_PASS_PREDICT  = 0,
    AVBD_PASS_SWEEP    = 1,
    AVBD_PASS_DUAL     = 2,
    AVBD_PASS_FINALIZE = 3,
    AVBD_PASS_COUNT    = 4
};

typedef struct AvbdGPU {
    WGPUContext* ctx;
    bool         owns_ctx;
    uint32_t     max_bodies;
    uint32_t     max_constraints;
    uint32_t     num_bodies;
    uint32_t     num_constraints;

    WGPUBuffer   uni_buf;
    WGPUBuffer   uni_stage;
    WGPUBuffer   body_buf;
    WGPUBuffer   work_buf; /* Stores x0, q0, x_anc, th_anc, x_cur, th_cur (6 vec4<f32> per body) */
    WGPUBuffer   cons_buf;
    WGPUBuffer   read_buf;
    WGPUBuffer   nan_buf;
    WGPUBuffer   nan_map;

    WGPUComputePipeline pipes[AVBD_PASS_COUNT];
    WGPUBindGroup       bgs[AVBD_PASS_COUNT];

    float*       host_bodies;
    float*       host_cons;
    uint32_t     last_nans;
} AvbdGPU;

static WGPUBuffer avbd_wgpu_make_buf(WGPUContext* ctx, uint64_t size, WGPUBufferUsage usage) {
    WGPUBufferDescriptor d = {.usage = usage, .size = size, .mappedAtCreation = 0};
    return wgpuDeviceCreateBuffer(ctx->device, &d);
}

static WGPUBindGroup avbd_wgpu_make_bg(WGPUContext* ctx, WGPUComputePipeline pipe, WGPUBindGroupEntry* entries, uint32_t count) {
    WGPUBindGroupLayout bgl = wgpuComputePipelineGetBindGroupLayout(pipe, 0);
    if (!bgl) return NULL;
    WGPUBindGroupDescriptor d = {.layout = bgl, .entryCount = count, .entries = entries};
    WGPUBindGroup bg = wgpuDeviceCreateBindGroup(ctx->device, &d);
    wgpuBindGroupLayoutRelease(bgl);
    return bg;
}

static AvbdGPU* avbd_gpu_create_with_ctx(WGPUContext* ext_ctx, const char* wgsl_src, int max_bodies, int max_cons) {
    if (!wgsl_src || max_bodies <= 0) return NULL;
    bool owns = false;
    WGPUContext* ctx = ext_ctx;
    if (!ctx) {
        ctx = wgpu_context_create();
        owns = true;
    }
    if (!ctx) return NULL;

    AvbdGPU* g = (AvbdGPU*)calloc(1, sizeof(AvbdGPU));
    if (!g) return NULL;
    g->ctx             = ctx;
    g->owns_ctx        = owns;
    g->max_bodies      = (uint32_t)max_bodies;
    g->max_constraints = (uint32_t)((max_cons > 0) ? max_cons : 16);

    WGPUBufferUsage rw  = WGPUBufferUsage_Storage | WGPUBufferUsage_CopySrc | WGPUBufferUsage_CopyDst;
    WGPUBufferUsage uni = WGPUBufferUsage_Uniform | WGPUBufferUsage_CopyDst;

    uint64_t body_bytes = (uint64_t)g->max_bodies * AVBD_GPU_BODY_VEC4S * 16ull;
    uint64_t cons_bytes = (uint64_t)g->max_constraints * AVBD_GPU_CONS_VEC4S * 16ull;

    g->uni_buf   = avbd_wgpu_make_buf(ctx, AVBD_GPU_UNI_BYTES, uni);
    g->uni_stage = avbd_wgpu_make_buf(ctx, 64u * AVBD_GPU_UNI_BYTES, WGPUBufferUsage_CopySrc | WGPUBufferUsage_CopyDst);
    g->body_buf  = avbd_wgpu_make_buf(ctx, body_bytes, rw);
    g->work_buf  = avbd_wgpu_make_buf(ctx, body_bytes, rw);
    g->cons_buf  = avbd_wgpu_make_buf(ctx, cons_bytes, rw);
    g->read_buf  = avbd_wgpu_make_buf(ctx, body_bytes, WGPUBufferUsage_MapRead | WGPUBufferUsage_CopyDst);
    g->nan_buf   = avbd_wgpu_make_buf(ctx, 16ull, rw);
    g->nan_map   = avbd_wgpu_make_buf(ctx, 16ull, WGPUBufferUsage_MapRead | WGPUBufferUsage_CopyDst);

    g->host_bodies = (float*)calloc((size_t)g->max_bodies * AVBD_GPU_BODY_VEC4S * 4u, sizeof(float));
    g->host_cons   = (float*)calloc((size_t)g->max_constraints * AVBD_GPU_CONS_VEC4S * 4u, sizeof(float));

    const char* entry_names[AVBD_PASS_COUNT] = {
        "cs_predict", "cs_sweep", "cs_dual", "cs_finalize"
    };
    for (int i = 0; i < AVBD_PASS_COUNT; ++i) {
        g->pipes[i] = wgpu_create_compute_pipeline(ctx, wgsl_src, entry_names[i]);
        if (!g->pipes[i]) {
            printf("AVBD GPU pipeline [%s] compile failed: %s\n", entry_names[i], wgpu_last_error());
            return NULL;
        }
    }

    /* Match exact statically-referenced bindings per entry point for WebGPU `layout: auto`! */
    WGPUBindGroupEntry e_pred[4] = {
        {.binding = 0, .buffer = g->uni_buf,  .size = WGPU_WHOLE_SIZE},
        {.binding = 1, .buffer = g->body_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 2, .buffer = g->work_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 3, .buffer = g->cons_buf, .size = WGPU_WHOLE_SIZE},
    };
    WGPUBindGroupEntry e_sweep[4] = {
        {.binding = 0, .buffer = g->uni_buf,  .size = WGPU_WHOLE_SIZE},
        {.binding = 1, .buffer = g->body_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 2, .buffer = g->work_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 3, .buffer = g->cons_buf, .size = WGPU_WHOLE_SIZE},
    };
    WGPUBindGroupEntry e_dual[3] = {
        {.binding = 0, .buffer = g->uni_buf,  .size = WGPU_WHOLE_SIZE},
        {.binding = 2, .buffer = g->work_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 3, .buffer = g->cons_buf, .size = WGPU_WHOLE_SIZE},
    };
    WGPUBindGroupEntry e_fin[4] = {
        {.binding = 0, .buffer = g->uni_buf,  .size = WGPU_WHOLE_SIZE},
        {.binding = 1, .buffer = g->body_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 2, .buffer = g->work_buf, .size = WGPU_WHOLE_SIZE},
        {.binding = 4, .buffer = g->nan_buf,  .size = WGPU_WHOLE_SIZE},
    };

    g->bgs[AVBD_PASS_PREDICT]  = avbd_wgpu_make_bg(ctx, g->pipes[AVBD_PASS_PREDICT],  e_pred,  4);
    g->bgs[AVBD_PASS_SWEEP]    = avbd_wgpu_make_bg(ctx, g->pipes[AVBD_PASS_SWEEP],    e_sweep, 4);
    g->bgs[AVBD_PASS_DUAL]     = avbd_wgpu_make_bg(ctx, g->pipes[AVBD_PASS_DUAL],     e_dual,  3);
    g->bgs[AVBD_PASS_FINALIZE] = avbd_wgpu_make_bg(ctx, g->pipes[AVBD_PASS_FINALIZE], e_fin,   4);
    return g;
}

static AvbdGPU* avbd_gpu_create(const char* wgsl_src, int max_bodies, int max_cons) {
    return avbd_gpu_create_with_ctx(NULL, wgsl_src, max_bodies, max_cons);
}

static void avbd_gpu_set_counts(AvbdGPU* g, int nb, int nc) {
    if (!g) return;
    g->num_bodies      = (nb < 0) ? 0u : ((uint32_t)nb > g->max_bodies ? g->max_bodies : (uint32_t)nb);
    g->num_constraints = (nc < 0) ? 0u : ((uint32_t)nc > g->max_constraints ? g->max_constraints : (uint32_t)nc);
}

static void avbd_gpu_pack_body(
    AvbdGPU* g, int idx,
    double px, double py, double pz, double inv_m,
    double qx, double qy, double qz, double qw,
    double vx, double vy, double vz, double inv_i,
    double wx, double wy, double wz, double radius,
    double mu, double rest, double ldamp, double adamp,
    double fx, double fy, double fz
) {
    if (!g || idx < 0 || (uint32_t)idx >= g->max_bodies) return;
    float* dst = &g->host_bodies[(size_t)idx * 24u];
    dst[0]  = (float)px; dst[1]  = (float)py; dst[2]  = (float)pz; dst[3]  = (float)inv_m;
    dst[4]  = (float)qx; dst[5]  = (float)qy; dst[6]  = (float)qz; dst[7]  = (float)qw;
    dst[8]  = (float)vx; dst[9]  = (float)vy; dst[10] = (float)vz; dst[11] = (float)inv_i;
    dst[12] = (float)wx; dst[13] = (float)wy; dst[14] = (float)wz; dst[15] = (float)radius;
    dst[16] = (float)mu; dst[17] = (float)rest; dst[18] = (float)ldamp; dst[19] = (float)adamp;
    dst[20] = (float)fx; dst[21] = (float)fy; dst[22] = (float)fz; dst[23] = 0.0f;
}

static float avbd_u32_bits_to_f32(uint32_t u) {
    float f = 0.0f;
    memcpy(&f, &u, sizeof(float));
    return f;
}

static void avbd_gpu_pack_constraint(
    AvbdGPU* g, int idx, int kind, int body_a, int body_b, double rest_len,
    double ax, double ay, double az, double kappa,
    double bx, double by, double bz, double kappa_max,
    double nx, double ny, double nz, double mu
) {
    if (!g || idx < 0 || (uint32_t)idx >= g->max_constraints) return;
    float* dst = &g->host_cons[(size_t)idx * 20u];
    uint32_t ub = (body_b < 0) ? 0xFFFFFFFFu : (uint32_t)body_b;
    dst[0]  = avbd_u32_bits_to_f32((uint32_t)kind);
    dst[1]  = avbd_u32_bits_to_f32((uint32_t)body_a);
    dst[2]  = avbd_u32_bits_to_f32(ub);
    dst[3]  = (float)rest_len;
    dst[4]  = (float)ax; dst[5]  = (float)ay; dst[6]  = (float)az; dst[7]  = (float)kappa;
    dst[8]  = (float)bx; dst[9]  = (float)by; dst[10] = (float)bz; dst[11] = (float)kappa_max;
    dst[12] = (float)nx; dst[13] = (float)ny; dst[14] = (float)nz; dst[15] = (float)mu;
    dst[16] = 0.0f; dst[17] = 0.0f; dst[18] = 0.0f; dst[19] = 0.0f;
}

static void avbd_gpu_upload(AvbdGPU* g) {
    if (!g) return;
    if (g->num_bodies > 0u) {
        wgpuQueueWriteBuffer(g->ctx->queue, g->body_buf, 0, g->host_bodies, (size_t)g->num_bodies * 96u);
    }
    if (g->num_constraints > 0u) {
        wgpuQueueWriteBuffer(g->ctx->queue, g->cons_buf, 0, g->host_cons, (size_t)g->num_constraints * 80u);
    }
}

static void avbd_gpu_step(AvbdGPU* g, double dt, int sweeps, double grav_y, int collide_sdf) {
    if (!g || g->num_bodies == 0u) return;
    int n_sw = (sweeps < 1) ? 1 : ((sweeps > 24) ? 24 : sweeps);

    /* Stage per-(sweep, parity) uniform blocks so the entire multi-sweep solve runs in ONE GPU submit! */
    float stage[64 * 16] = {0};
    int total_blocks = 1 + n_sw * 2;
    if (total_blocks > 64) total_blocks = 64;

    for (int blk = 0; blk < total_blocks; ++blk) {
        float* u = &stage[blk * 16];
        u[0] = (float)dt;
        u[1] = (float)(1.0 / fmax(1e-7, dt));
        u[2] = (float)grav_y;
        u[3] = (float)collide_sdf;
        u[4] = avbd_u32_bits_to_f32(g->num_bodies);
        u[5] = avbd_u32_bits_to_f32(g->num_constraints);
        u[6] = avbd_u32_bits_to_f32((blk > 0) ? (uint32_t)((blk - 1) & 1) : 0u);
        u[7] = avbd_u32_bits_to_f32((blk > 0) ? (uint32_t)((blk - 1) >> 1) : 0u);
    }
    wgpuQueueWriteBuffer(g->ctx->queue, g->uni_stage, 0, stage, (size_t)total_blocks * AVBD_GPU_UNI_BYTES);

    uint32_t wg_b = (g->num_bodies + 63u) / 64u;
    uint32_t wg_c = (g->num_constraints + 63u) / 64u;
    uint32_t wg_p = (wg_b > wg_c) ? wg_b : wg_c;

    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(g->ctx->device, NULL);
    wgpuCommandEncoderCopyBufferToBuffer(enc, g->uni_stage, 0, g->uni_buf, 0, AVBD_GPU_UNI_BYTES);

    /* 1. Inertial Prediction + Constraint Warmstart Decay */
    {
        WGPUComputePassEncoder p = wgpuCommandEncoderBeginComputePass(enc, NULL);
        wgpuComputePassEncoderSetPipeline(p, g->pipes[AVBD_PASS_PREDICT]);
        wgpuComputePassEncoderSetBindGroup(p, 0, g->bgs[AVBD_PASS_PREDICT], 0, NULL);
        wgpuComputePassEncoderDispatchWorkgroups(p, wg_p, 1u, 1u);
        wgpuComputePassEncoderEnd(p);
        wgpuComputePassEncoderRelease(p);
    }

    /* 2. Two-Color Parity Sweeps + Augmented Lagrangian Dual Ramp */
    for (int sw = 0; sw < n_sw; ++sw) {
        for (int par = 0; par < 2; ++par) {
            int blk = 1 + sw * 2 + par;
            if (blk < 64) {
                wgpuCommandEncoderCopyBufferToBuffer(
                    enc, g->uni_stage, (uint64_t)blk * AVBD_GPU_UNI_BYTES, g->uni_buf, 0, AVBD_GPU_UNI_BYTES
                );
            }
            WGPUComputePassEncoder p = wgpuCommandEncoderBeginComputePass(enc, NULL);
            wgpuComputePassEncoderSetPipeline(p, g->pipes[AVBD_PASS_SWEEP]);
            wgpuComputePassEncoderSetBindGroup(p, 0, g->bgs[AVBD_PASS_SWEEP], 0, NULL);
            wgpuComputePassEncoderDispatchWorkgroups(p, wg_b, 1u, 1u);
            wgpuComputePassEncoderEnd(p);
            wgpuComputePassEncoderRelease(p);
        }
        if (g->num_constraints > 0u) {
            WGPUComputePassEncoder p = wgpuCommandEncoderBeginComputePass(enc, NULL);
            wgpuComputePassEncoderSetPipeline(p, g->pipes[AVBD_PASS_DUAL]);
            wgpuComputePassEncoderSetBindGroup(p, 0, g->bgs[AVBD_PASS_DUAL], 0, NULL);
            wgpuComputePassEncoderDispatchWorkgroups(p, wg_c, 1u, 1u);
            wgpuComputePassEncoderEnd(p);
            wgpuComputePassEncoderRelease(p);
        }
    }

    /* 3. Finalize Pose, Velocities & IEEE-754 NaN Sentinel */
    {
        WGPUComputePassEncoder p = wgpuCommandEncoderBeginComputePass(enc, NULL);
        wgpuComputePassEncoderSetPipeline(p, g->pipes[AVBD_PASS_FINALIZE]);
        wgpuComputePassEncoderSetBindGroup(p, 0, g->bgs[AVBD_PASS_FINALIZE], 0, NULL);
        wgpuComputePassEncoderDispatchWorkgroups(p, wg_b, 1u, 1u);
        wgpuComputePassEncoderEnd(p);
        wgpuComputePassEncoderRelease(p);
    }

    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, NULL);
    wgpuCommandEncoderRelease(enc);
    wgpuQueueSubmit(g->ctx->queue, 1, &cmd);
    wgpuCommandBufferRelease(cmd);
}

static bool g_avbd_map_busy = false;
static void avbd_map_done_cb(WGPUMapAsyncStatus status, WGPUStringView msg, void* ud1, void* ud2) {
    (void)status; (void)msg; (void)ud1; (void)ud2;
    g_avbd_map_busy = false;
}

static int avbd_gpu_download_sync(AvbdGPU* g) {
    if (!g || g->num_bodies == 0u) return 0;
    uint64_t bytes = (uint64_t)g->num_bodies * 96ull;

    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(g->ctx->device, NULL);
    wgpuCommandEncoderCopyBufferToBuffer(enc, g->body_buf, 0, g->read_buf, 0, bytes);
    wgpuCommandEncoderCopyBufferToBuffer(enc, g->nan_buf,  0, g->nan_map,  0, 16ull);
    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, NULL);
    wgpuCommandEncoderRelease(enc);
    wgpuQueueSubmit(g->ctx->queue, 1, &cmd);
    wgpuCommandBufferRelease(cmd);

    g_avbd_map_busy = true;
    WGPUBufferMapCallbackInfo cb1 = {.mode = WGPUCallbackMode_AllowSpontaneous, .callback = avbd_map_done_cb};
    wgpuBufferMapAsync(g->read_buf, WGPUMapMode_Read, 0, bytes, cb1);
    while (g_avbd_map_busy) wgpuInstanceProcessEvents(g->ctx->instance);
    const void* p1 = wgpuBufferGetConstMappedRange(g->read_buf, 0, bytes);
    if (p1) memcpy(g->host_bodies, p1, bytes);
    wgpuBufferUnmap(g->read_buf);

    g_avbd_map_busy = true;
    WGPUBufferMapCallbackInfo cb2 = {.mode = WGPUCallbackMode_AllowSpontaneous, .callback = avbd_map_done_cb};
    wgpuBufferMapAsync(g->nan_map, WGPUMapMode_Read, 0, 16ull, cb2);
    while (g_avbd_map_busy) wgpuInstanceProcessEvents(g->ctx->instance);
    const uint32_t* p2 = (const uint32_t*)wgpuBufferGetConstMappedRange(g->nan_map, 0, 16ull);
    if (p2) g->last_nans = p2[0];
    wgpuBufferUnmap(g->nan_map);

    return (int)g->last_nans;
}

static double avbd_gpu_body_field(AvbdGPU* g, int idx, int slot) {
    if (!g || idx < 0 || (uint32_t)idx >= g->max_bodies || slot < 0 || slot >= 24) return 0.0;
    return (double)g->host_bodies[(size_t)idx * 24u + (uint32_t)slot];
}

#endif /* CARP_AVBD_WGPU_H */
