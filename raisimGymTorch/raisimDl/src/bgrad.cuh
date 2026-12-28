// The row-major derivative dW = G^T X is the column-major product X^T G.
// BGRADB sums G's rows in the same call. The plans store no owned tensor data.
#include <map>
#include <tuple>

namespace grad {
struct Cached {
  Plan p;
  cublasLtMatmulAlgo_t algorithm{};
  size_t workspace = 0;
  int status = 0;

  int init(cublasLtHandle_t handle, int rows, int in, int out, bf* db, size_t bytes, int choice) {
    TRY(cublasLtMatmulDescCreate(&p.op, CUBLAS_COMPUTE_32F, CUDA_R_32F));
    cublasOperation_t tb = CUBLAS_OP_T;
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_TRANSB, &tb, sizeof(tb)));
    cublasLtEpilogue_t epi = CUBLASLT_EPILOGUE_BGRADB;
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_EPILOGUE, &epi, sizeof(epi)));
    TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_BIAS_POINTER, &db, sizeof(db)));
    TRY(cublasLtMatrixLayoutCreate(&p.a, CUDA_R_16BF, in, rows, in));
    TRY(cublasLtMatrixLayoutCreate(&p.b, CUDA_R_16BF, out, rows, out));
    TRY(cublasLtMatrixLayoutCreate(&p.c, CUDA_R_16BF, in, out, in));
    TRY(cublasLtMatmulPreferenceCreate(&p.pref));
    TRY(cublasLtMatmulPreferenceSetAttribute(p.pref, CUBLASLT_MATMUL_PREF_MAX_WORKSPACE_BYTES,
                                             &bytes, sizeof(bytes)));
    cublasLtMatmulHeuristicResult_t plans[16];
    int count = 0;
    TRY(cublasLtMatmulAlgoGetHeuristic(handle, p.op, p.a, p.b, p.c, p.c, p.pref, 16, plans,
                                       &count));
    if (choice < 0 || choice >= count || plans[choice].state != CUBLAS_STATUS_SUCCESS) return -1;
    algorithm = plans[choice].algo;
    workspace = plans[choice].workspaceSize;
    return 0;
  }
};
struct Device {
  Context context;
  std::map<std::tuple<int, int, int, int>, Cached> plans;
};

extern "C" int weight_bias_grad(cudaStream_t st, int rows, int in, int out, const bf* g,
                                const bf* x, bf* db, bf* dw, void* ws, size_t bytes, int choice) {
  if ((rows != 2400 && rows != 6144 && rows != 10000) ||
      !((in == 256 && (out == 256 || out == 768 || out == 1024)) || (in == 1024 && out == 256)))
    return -1;
  static thread_local std::map<int, Device> cache;
  int device;
  if (cudaGetDevice(&device) != cudaSuccess) return -2;
  auto& state = cache[device];
  auto& h = state.context.h;
  if (!h) TRY(cublasLtCreate(&h));
  auto [it, init] = state.plans.try_emplace(std::make_tuple(rows, in, out, choice));
  auto& plan = it->second;
  if (init) plan.status = plan.init(h, rows, in, out, db, bytes, choice);
  if (plan.status != 0) return plan.status;
  if (plan.workspace > bytes) return -1;
  auto& p = plan.p;
  // A caller may supply new gradient storage on every call and capture.
  TRY(cublasLtMatmulDescSetAttribute(p.op, CUBLASLT_MATMUL_DESC_BIAS_POINTER, &db, sizeof(db)));
  float alpha = 1.f, beta = 0.f;
  TRY(cublasLtMatmul(h, p.op, &alpha, x, p.a, g, p.b, &beta, dw, p.c, dw, p.c, &plan.algorithm, ws,
                     bytes, st));
  return 0;
}
}  // namespace grad
