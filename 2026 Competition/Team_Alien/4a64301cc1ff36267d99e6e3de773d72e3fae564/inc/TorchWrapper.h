/*
 * C-linkage wrapper for TorchScript inference.
 * This isolates LibTorch (which may use _GLIBCXX_USE_CXX11_ABI=0) from the
 * main binary (which uses ABI=1 to match system Boost).
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque handle to a loaded TorchScript model */
typedef struct TorchModel TorchModel;

/* Load a TorchScript model. Returns NULL on failure. */
TorchModel* torch_model_load(const char* model_path);

/*
 * Batch inference: features is a row-major [n x feature_dim] float array.
 * results is an int array of size n, filled with predicted class (0=STOP, 1=GO).
 * Returns 0 on success, -1 on failure.
 */
int torch_model_predict(TorchModel* model, const float* features,
                        int n, int feature_dim, int* results);

/* Free a loaded model. */
void torch_model_free(TorchModel* model);

#ifdef __cplusplus
}
#endif
