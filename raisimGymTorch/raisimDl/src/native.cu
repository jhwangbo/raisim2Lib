// Fixed shapes for the example GRU and Transformer policies. All pointers are borrowed on
// PyTorch's current CUDA stream. No allocation or host synchronization here.
#include <cuda_bf16.h>
#include <cuda_runtime.h>
#include <math_constants.h>
using bf = __nv_bfloat16;
constexpr int H = 256;
__device__ float sigmoid(float x) { return 1.f / (1.f + __expf(-x)); }

// GRU with PyTorch's reset-after-projection convention. Emit the unmasked
// output for the action head and the masked state for the following step.
template <bool Save>
__global__ void gates(const float* x, const float* w, const float* bx, const float* bw,
                      const float* prev, const float* keep, float* out, float* next, float* saved) {
  int b = blockIdx.x, j = threadIdx.x, i = b * H + j, a = b * 3 * H + j;
  float r = sigmoid((x[a] + bx[j]) + (w[a] + bw[j]));
  float z = sigmoid((x[a + H] + bx[j + H]) + (w[a + H] + bw[j + H]));
  float l = w[a + 2 * H] + bw[j + 2 * H];
  float n = tanhf(x[a + 2 * H] + bx[j + 2 * H] + r * l);
  float y = n + z * (prev[i] - n);
  out[i] = y;
  next[i] = y * keep[b];
  if constexpr (Save) {
    int p = b * 4 * H + j;
    saved[p] = r;
    saved[p + H] = z;
    saved[p + 2 * H] = n;
    saved[p + 3 * H] = l;
  }
}

__global__ void gates_grad(const float* saved, const float* prev, const float* keep,
                           const float* dy, float* dh, float* dxp, float* dhp) {
  int b = blockIdx.x, j = threadIdx.x, i = b * H + j, a = b * 3 * H + j, p = b * 4 * H + j;
  float r = saved[p], z = saved[p + H], n = saved[p + 2 * H], l = saved[p + 3 * H];
  float g = dy[i] + dh[i] * keep[b];
  float gn = g * (1 - z) * (1 - n * n);
  float gr = gn * l * r * (1 - r), gz = g * (prev[i] - n) * z * (1 - z);
  dxp[a] = dhp[a] = gr;
  dxp[a + H] = dhp[a + H] = gz;
  dxp[a + 2 * H] = gn;
  dhp[a + 2 * H] = gn * r;
  dh[i] = g * z;
}
extern "C" int gru_f(cudaStream_t s, int b, const float* x, const float* w, const float* bx,
                     const float* bw, const float* prev, const float* keep, float* out, float* next,
                     float* saved) {
  if (saved)
    gates<true><<<b, H, 0, s>>>(x, w, bx, bw, prev, keep, out, next, saved);
  else
    gates<false><<<b, H, 0, s>>>(x, w, bx, bw, prev, keep, out, next, nullptr);
  return cudaGetLastError();
}
extern "C" int gru_b(cudaStream_t s, int b, const float* saved, const float* prev,
                     const float* keep, const float* dy, float* dh, float* dxp, float* dhp) {
  gates_grad<<<b, H, 0, s>>>(saved, prev, keep, dy, dh, dxp, dhp);
  return cudaGetLastError();
}

// A single causal query per environment and head. Each row has its own
// position, so resetting an episode only resets the counter. The current
// token comes directly from QKV. No stale cache entry is visible after reset.
struct alignas(16) Vec {
  bf v[8];
};
template <int W, int S = 64>
__global__ void decode(const Vec* qkv, Vec* keys, Vec* values, const int* pos, Vec* out) {
  constexpr int D = 8, A = 4;
  constexpr int N = S / (4 * W);
  int head = blockIdx.x, b = head / A, h = head % A, t = threadIdx.x, lane = t % 8;
  int base = (b * 3 * A + h) * D + lane, start = head * S * D + lane;
  int last = pos[b] & (S - 1);
  Vec q = qkv[base];
  __shared__ float scores[S], partial[W][64];
  Vec v[N];
#pragma unroll
  for (int m = 0; m < N; m++) {
    int row = t / 8 + m * 4 * W;
    Vec k;
    if (row == last) {
      k = qkv[base + A * D];
      v[m] = qkv[base + 2 * A * D];
      keys[start + row * D] = k;
      values[start + row * D] = v[m];
    } else if (row < last) {
      k = keys[start + row * D];
      v[m] = values[start + row * D];
    } else {
      k = {};
      v[m] = {};
    }
    float acc = 0;
#pragma unroll
    for (int j = 0; j < 8; j++) acc += float(q.v[j]) * float(k.v[j]);
    for (int i = 4; i; i >>= 1) acc += __shfl_xor_sync(0xffffffff, acc, i);
    if (!lane) scores[row] = (row <= last ? acc * .125f : -CUDART_INF_F);
  }
  __syncthreads();
  if (t < 32) {
    float a = scores[t], c = S == 64 ? scores[t + 32] : -CUDART_INF_F, peak = fmaxf(a, c);
    for (int i = 16; i; i >>= 1) peak = fmaxf(peak, __shfl_xor_sync(0xffffffff, peak, i));
    a = __expf(a - peak);
    c = __expf(c - peak);
    float sum = a + c;
    for (int i = 16; i; i >>= 1) sum += __shfl_xor_sync(0xffffffff, sum, i);
    scores[t] = a / sum;
    if constexpr (S == 64) scores[t + 32] = c / sum;
  }
  __syncthreads();
#pragma unroll
  for (int j = 0; j < 8; j++) {
    float acc = 0;
#pragma unroll
    for (int m = 0; m < N; m++) acc += float(v[m].v[j]) * scores[t / 8 + m * 4 * W];
    acc += __shfl_xor_sync(0xffffffff, acc, 8);
    acc += __shfl_xor_sync(0xffffffff, acc, 16);
    if (t % 32 < 8) partial[t / 32][lane * 8 + j] = acc;
  }
  __syncthreads();
  if (t < 64) {
    float val = 0;
#pragma unroll
    for (int w = 0; w < W; w++) val += partial[w][t];
    reinterpret_cast<bf*>(out)[head * 64 + t] = bf(val);
  }
}
extern "C" int attention(cudaStream_t s, int b, const Vec* q, Vec* k, Vec* v, const int* pos,
                         Vec* out, int warps, int tokens) {
  if (tokens == 32) {
    if (warps == 2)
      decode<2, 32><<<b * 4, 64, 0, s>>>(q, k, v, pos, out);
    else if (warps == 4)
      decode<4, 32><<<b * 4, 128, 0, s>>>(q, k, v, pos, out);
    else
      decode<8, 32><<<b * 4, 256, 0, s>>>(q, k, v, pos, out);
    return cudaGetLastError();
  }
  if (tokens != 64) return -1;
  if (warps == 2)
    decode<2><<<b * 4, 64, 0, s>>>(q, k, v, pos, out);
  else if (warps == 4)
    decode<4><<<b * 4, 128, 0, s>>>(q, k, v, pos, out);
  else
    decode<8><<<b * 4, 256, 0, s>>>(q, k, v, pos, out);
  return cudaGetLastError();
}

#include <cublasLt.h>
// BF16 feed-forward projections. Treat row-major storage as transposed
// column-major matrices. Mode 0 = GELU, 1 = GELU + save, 2 = dGELU,
// 3 = residual + linear. Algorithms are chosen outside graph replay.
struct Context {
  cublasLtHandle_t h = nullptr;
  ~Context() {
    if (h) cublasLtDestroy(h);
  }
};
struct Plan {
  cublasLtMatmulDesc_t op = nullptr;
  cublasLtMatrixLayout_t a = nullptr, b = nullptr, c = nullptr;
  cublasLtMatmulPreference_t pref = nullptr;
  ~Plan() {
    if (op) cublasLtMatmulDescDestroy(op);
    if (a) cublasLtMatrixLayoutDestroy(a);
    if (b) cublasLtMatrixLayoutDestroy(b);
    if (c) cublasLtMatrixLayoutDestroy(c);
    if (pref) cublasLtMatmulPreferenceDestroy(pref);
  }
};
#define TRY(expr)                                                     \
  do {                                                                \
    auto rc = (expr);                                                 \
    if (rc != CUBLAS_STATUS_SUCCESS) return 100 * __LINE__ + int(rc); \
  } while (0)
extern "C" int ff(cudaStream_t st, int rows, int mode, const bf* x, const bf* w, const bf* bias,
                  bf* aux, const bf* residual, bf* y, void* ws, size_t bytes, int choice) {
  static thread_local Context ctx;
  if (!ctx.h) TRY(cublasLtCreate(&ctx.h));
  Plan p;
  TRY(cublasLtMatmulDescCreate(&p.op, CUBLAS_COMPUTE_32F, CUDA_R_32F));
  cublasOperation_t trans = mode == 2 ? CUBLAS_OP_N : CUBLAS_OP_T;
  TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_TRANSA, &trans, sizeof(trans)));
  cublasLtEpilogue_t epi[] = {CUBLASLT_EPILOGUE_GELU_BIAS, CUBLASLT_EPILOGUE_GELU_AUX_BIAS,
                              CUBLASLT_EPILOGUE_DGELU, CUBLASLT_EPILOGUE_BIAS,
                              CUBLASLT_EPILOGUE_BIAS};
  TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_EPILOGUE, &epi[mode],
                                     sizeof(epi[mode])));
  if (bias)
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_BIAS_POINTER, &bias,
                                       sizeof(bias)));
  int64_t m = mode >= 3 ? 256 : 1024, k = mode == 3 ? 1024 : 256;
  if (aux) {
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_EPILOGUE_AUX_POINTER, &aux,
                                       sizeof(aux)));
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_EPILOGUE_AUX_LD, &m, sizeof(m)));
  }
  if (mode == 2)
    TRY(cublasLtMatrixLayoutCreate(&p.a, CUDA_R_16BF, m, k, m));
  else
    TRY(cublasLtMatrixLayoutCreate(&p.a, CUDA_R_16BF, k, m, k));
  TRY(cublasLtMatrixLayoutCreate(&p.b, CUDA_R_16BF, k, rows, k));
  TRY(cublasLtMatrixLayoutCreate(&p.c, CUDA_R_16BF, m, rows, m));
  TRY(cublasLtMatmulPreferenceCreate(&p.pref));
  TRY(cublasLtMatmulPreferenceSetAttribute(p.pref, CUBLASLT_MATMUL_PREF_MAX_WORKSPACE_BYTES, &bytes,
                                           sizeof(bytes)));
  cublasLtMatmulHeuristicResult_t algos[8];
  int count = 0;
  TRY(cublasLtMatmulAlgoGetHeuristic(ctx.h, p.op, p.a, p.b, p.c, p.c, p.pref, 8, algos, &count));
  if (!count) return -1;
  float alpha = 1.f, beta = residual ? 1.f : 0.f;
  TRY(cublasLtMatmul(ctx.h, p.op, &alpha, w, p.a, x, p.b, &beta, residual ? residual : y, p.c, y,
                     p.c, &algos[choice < count ? choice : 0].algo, ws, bytes, st));
  return 0;
}

// For the small action head, accumulate all 12 dot products while the GRU
// output is still live in registers. One CTA per world, 8 warp partials.
__device__ float warp_sum(float x) {
#pragma unroll
  for (int d = 16; d; d >>= 1) x += __shfl_down_sync(0xffffffff, x, d);
  return x;
}
__global__ void gate_head(const float* x, const float* w, const float* bx, const float* bw,
                          const float* prev, const float* keep, const float* head,
                          const float* bias, float* actions, float* next) {
  int b = blockIdx.x, j = threadIdx.x, i = b * H + j, a = b * 3 * H + j;
  float r = sigmoid((x[a] + bx[j]) + (w[a] + bw[j]));
  float z = sigmoid((x[a + H] + bx[j + H]) + (w[a + H] + bw[j + H]));
  float n = tanhf(x[a + 2 * H] + bx[j + 2 * H] + r * (w[a + 2 * H] + bw[j + 2 * H]));
  float y = n + z * (prev[i] - n);
  next[i] = y * keep[b];
  __shared__ float dots[12][8];
#pragma unroll
  for (int k = 0; k < 12; k++) {
    float v = warp_sum(y * head[k * H + j]);
    if (j % 32 == 0) dots[k][j / 32] = v;
  }
  __syncthreads();
  if (j < 12) {
    float v = bias[j];
#pragma unroll
    for (int k = 0; k < 8; k++) v += dots[j][k];
    actions[b * 12 + j] = v;
  }
}
extern "C" int gru_head(cudaStream_t s, int b, const float* x, const float* w, const float* bx,
                        const float* bw, const float* prev, const float* keep, const float* head,
                        const float* bias, float* a, float* n) {
  gate_head<<<b, H, 0, s>>>(x, w, bx, bw, prev, keep, head, bias, a, n);
  return cudaGetLastError();
}
#include "bgrad.cuh"
#include "update.cuh"
