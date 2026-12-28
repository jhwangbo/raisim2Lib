// Use BF16 gradients directly, keep optimizer parameters and moments in FP32.
// A packed table passed by value is part of the captured graph, so it needs
// neither a host-to-device copy nor a device-side allocation on replay.
namespace update {
constexpr int kCapacity = 32;
constexpr int threads = 256;
struct Tensor {
  const bf* grad;
  bf* model;
  float *master, *m1, *m2, *step;
  int size, block;
};
struct Group {
  Tensor param[kCapacity];
  int count;
};
__device__ int locate(const Group& g) {
  const int i = threadIdx.x % 32;
  unsigned mask = __ballot_sync(0xffffffff, i < g.count && g.param[i].block <= blockIdx.x);
  return __popc(mask) - 1;
}
__device__ float block_sum(float x) {
  __shared__ float tmp[threads / 32];
  x = warp_sum(x);
  if (threadIdx.x % 32 == 0) tmp[threadIdx.x / 32] = x;
  __syncthreads();
  float v = threadIdx.x < threads / 32 ? tmp[threadIdx.x] : 0.f;
  return warp_sum(v);
}
struct alignas(8) Four {
  bf v[4];
};

__global__ void norm(const __grid_constant__ Group g, float* sums) {
  const Tensor& p = g.param[locate(g)];
  int i = (blockIdx.x - p.block) * threads + threadIdx.x;
  float sum = 0.f;
  if (i * 4 < p.size) {
    Four v = reinterpret_cast<const Four*>(p.grad)[i];
#pragma unroll
    for (int j = 0; j < 4; j++) sum += float(v.v[j]) * float(v.v[j]);
  }
  float total = block_sum(sum);
  if (threadIdx.x == 0) sums[blockIdx.x] = total;
}

__global__ void scales(const __grid_constant__ Group g, float* sums, int blocks, float lr, float b1,
                       float b2, float max_norm) {
  float v = 0;
  for (int i = threadIdx.x; i < blocks; i += threads) v += sums[i];
  float norm = sqrtf(block_sum(v));
  // Publish all coefficients after reading the last norm partial.
  __syncthreads();
  if (threadIdx.x == 0) {
    float scale = max_norm / (norm + 1e-6f);
    sums[0] = scale > 1.f ? 1.f : scale;
  }
  if (threadIdx.x < g.count) {
    float* step = g.param[threadIdx.x].step;
    float s = *step + 1.f;
    *step = s;
    sums[1 + threadIdx.x] = lr / (1.f - powf(b1, s));
    sums[1 + kCapacity + threadIdx.x] = sqrtf(1.f - powf(b2, s));
  }
}

__global__ void adam(const __grid_constant__ Group g, const float* scales, float b1, float b2,
                     float eps) {
  int id = locate(g);
  const Tensor& p = g.param[id];
  int i = (blockIdx.x - p.block) * threads + threadIdx.x;
  if (i * 4 >= p.size) return;
  float gain = scales[1 + id], corr = scales[1 + kCapacity + id], clip = scales[0];
  Four grad = reinterpret_cast<const Four*>(p.grad)[i], out;
  float4 m = reinterpret_cast<float4*>(p.m1)[i], v = reinterpret_cast<float4*>(p.m2)[i];
  float4 w = reinterpret_cast<float4*>(p.master)[i];
#pragma unroll
  for (int j = 0; j < 4; j++) {
    float d = clip * float(grad.v[j]);
    float& a = reinterpret_cast<float*>(&m)[j];
    float& b = reinterpret_cast<float*>(&v)[j];
    float& x = reinterpret_cast<float*>(&w)[j];
    // Match torch fused Adam rounding for the two moment updates.
    a = fmaf(b1, a, fmaf(-b1, d, d));
    b = fmaf(b2, b, fmaf(-b2, d * d, d * d));
    x -= gain * a / (sqrtf(b) / corr + eps);
    out.v[j] = bf(x);
  }
  reinterpret_cast<float4*>(p.m1)[i] = m;
  reinterpret_cast<float4*>(p.m2)[i] = v;
  reinterpret_cast<float4*>(p.master)[i] = w;
  reinterpret_cast<Four*>(p.model)[i] = out;
}
extern "C" int update_adam(cudaStream_t stream, const Tensor* p, int count, float* scratch,
                           int scratch_size, float lr, double b1, double b2, float eps,
                           float max_norm) {
  if (count < 1 || count > kCapacity) return -1;
  Group g{};
  g.count = count;
  int blocks = 0;
  for (int i = 0; i < count; i++) {
    g.param[i] = p[i];
    if (p[i].size <= 0 || p[i].size % 4 != 0) return -1;
    g.param[i].block = blocks;
    blocks += (p[i].size + threads * 4 - 1) / (threads * 4);
  }
  if (scratch_size < blocks || scratch_size < 1 + 2 * kCapacity) return -1;
  norm<<<blocks, threads, 0, stream>>>(g, scratch);
  scales<<<1, threads, 0, stream>>>(g, scratch, blocks, lr, b1, b2, max_norm);
  adam<<<blocks, threads, 0, stream>>>(g, scratch, float(b1), float(b2), eps);
  return cudaGetLastError();
}
}  // namespace update
