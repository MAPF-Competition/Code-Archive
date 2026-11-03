/*
 * TorchScript inference wrapper — compiled as a separate shared library
 * with LibTorch's ABI flags, isolating it from the main binary's ABI.
 */
#include "TorchWrapper.h"
#include <torch/script.h>
#include <iostream>

struct TorchModel {
    torch::jit::script::Module module;
};

extern "C" {

TorchModel* torch_model_load(const char* model_path) {
    try {
        auto* model = new TorchModel();
        model->module = torch::jit::load(std::string(model_path));
        model->module.eval();
        return model;
    } catch (const std::exception& e) {
        std::cerr << "[TorchWrapper] Failed to load model: " << e.what() << std::endl;
        return nullptr;
    }
}

int torch_model_predict(TorchModel* model, const float* features,
                        int n, int feature_dim, int* results) {
    try {
        torch::NoGradGuard no_grad;
        auto input = torch::from_blob(
            const_cast<float*>(features), {n, feature_dim}, torch::kFloat32
        );
        auto output = model->module.forward({input}).toTuple();
        auto logits = output->elements()[0].toTensor();  // (n, 2)
        auto actions = logits.argmax(1);                  // (n,)
        auto accessor = actions.accessor<long, 1>();
        for (int i = 0; i < n; i++) {
            results[i] = (int)accessor[i];
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[TorchWrapper] Inference failed: " << e.what() << std::endl;
        return -1;
    }
}

void torch_model_free(TorchModel* model) {
    delete model;
}

} // extern "C"
