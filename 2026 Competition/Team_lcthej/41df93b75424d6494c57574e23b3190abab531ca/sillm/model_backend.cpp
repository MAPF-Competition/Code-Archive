#include "model_backend.h"

#include <filesystem>
#include <stdexcept>
#include <utility>

#ifdef SILLM_HAS_TORCH
#include <torch/script.h>
#include <torch/torch.h>
#endif

#include "SharedEnv.h"

namespace sillm {
namespace {

#ifdef SILLM_HAS_TORCH
class TorchScriptPolicy final : public NeuralPolicy {
public:
    TorchScriptPolicy(const std::string& path, const std::string& device): device_string_(device)
    {
        module_ = torch::jit::load(path);
        if (device == "cuda" || device == "gpu")
        {
            if (!torch::cuda::is_available()) throw std::runtime_error("TorchScript requested CUDA but CUDA is unavailable");
            device_ = torch::Device(torch::kCUDA);
        }
        else
        {
            device_ = torch::Device(torch::kCPU);
        }
        module_.to(device_);
        module_.eval();
        available_ = true;
    }

    bool isAvailable() const override { return available_; }

    PolicyOutput infer(const ObservationBatch& observations) override
    {
        PolicyOutput out;
        out.batch = observations.batch;
        if (!available_)
        {
            out.available = false;
            out.error = "TorchScript policy is not loaded";
            return out;
        }
        std::string validation_error;
        if (!observations.validate(&validation_error))
        {
            out.available = false;
            out.error = "invalid observation batch: " + validation_error;
            return out;
        }
        try
        {
            std::vector<int64_t> shape = {observations.batch, observations.channels, observations.height, observations.width};
            torch::Tensor input = torch::from_blob(const_cast<float*>(observations.data.data()), shape, torch::kFloat32).clone().to(device_);
            torch::NoGradGuard no_grad;
            torch::jit::IValue raw = module_.forward({input});
            torch::Tensor logits;
            if (raw.isTensor()) logits = raw.toTensor();
            else if (raw.isTuple() && !raw.toTuple()->elements().empty() && raw.toTuple()->elements()[0].isTensor()) logits = raw.toTuple()->elements()[0].toTensor();
            else throw std::runtime_error("TorchScript forward did not return a tensor or tensor-first tuple");
            logits = logits.to(torch::kCPU).to(torch::kFloat32).contiguous();
            if (logits.dim() != 2 || logits.size(0) != observations.batch || logits.size(1) != 5)
                throw std::runtime_error("TorchScript logits must have shape [batch,5]");
            out.available = true;
            out.logits.resize(observations.batch);
            auto accessor = logits.accessor<float, 2>();
            for (int n = 0; n < observations.batch; ++n)
                for (int a = 0; a < 5; ++a)
                    out.logits[n][a] = static_cast<double>(accessor[n][a]);
        }
        catch (const std::exception& e)
        {
            out.available = false;
            out.error = e.what();
        }
        return out;
    }

private:
    bool available_ = false;
    std::string device_string_;
    torch::Device device_{torch::kCPU};
    torch::jit::script::Module module_;
};
#endif

} // namespace

ModelLoadResult makeOnlinePolicy(const SharedEnvironment& env, const OnlineConfig& cfg)
{
    ModelLoadResult result;
#ifdef SILLM_HAS_TORCH
    result.backend_compiled = true;
#else
    result.backend_compiled = false;
#endif

    const std::string resolved_model = resolveAuxPath(env, cfg.model_path);
    if (resolved_model.empty())
    {
        result.policy = std::make_shared<UnavailablePolicy>("no SILLM model path configured");
        result.message = "no SILLM model path configured";
        if (cfg.require_model) throw std::runtime_error(result.message);
        return result;
    }
    if (!std::filesystem::exists(resolved_model))
    {
        result.policy = std::make_shared<UnavailablePolicy>("SILLM model file is missing: " + resolved_model);
        result.message = "SILLM model file is missing: " + resolved_model;
        if (cfg.require_model) throw std::runtime_error(result.message);
        return result;
    }
    std::string checksum_error;
    if (!verifyFileSha256(resolved_model, cfg.model_sha256, &checksum_error))
    {
        result.policy = std::make_shared<UnavailablePolicy>(checksum_error);
        result.message = checksum_error;
        if (cfg.require_model) throw std::runtime_error(result.message);
        return result;
    }

#ifndef SILLM_HAS_TORCH
    result.policy = std::make_shared<UnavailablePolicy>("TorchScript backend was not compiled; cannot load " + resolved_model);
    result.message = "TorchScript backend was not compiled; cannot load " + resolved_model;
    if (cfg.require_model) throw std::runtime_error(result.message);
    return result;
#else
    try
    {
        result.policy = std::make_shared<TorchScriptPolicy>(resolved_model, cfg.device);
        result.loaded_model = true;
        result.message = "loaded TorchScript SILLM model: " + resolved_model;
        return result;
    }
    catch (const std::exception& e)
    {
        result.policy = std::make_shared<UnavailablePolicy>(std::string("failed to load TorchScript SILLM model: ") + e.what());
        result.message = std::string("failed to load TorchScript SILLM model: ") + e.what();
        if (cfg.require_model) throw std::runtime_error(result.message);
        return result;
    }
#endif
}

} // namespace sillm
