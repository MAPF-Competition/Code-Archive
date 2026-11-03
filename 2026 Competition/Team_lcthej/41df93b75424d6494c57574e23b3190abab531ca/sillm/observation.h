#pragma once

#include <string>
#include <vector>

#include "guidance.h"
#include "types.h"

namespace sillm {

struct ObservationSpec {
    ObservationMode mode = ObservationMode::PaperV1;
    int radius = 4;
    std::vector<std::string> channel_names;

    int channels() const { return static_cast<int>(channel_names.size()); }
    int diameter() const { return radius * 2 + 1; }
};

struct ObservationBatch {
    ObservationSpec spec;
    int batch = 0;
    int channels = 0;
    int height = 0;
    int width = 0;
    std::vector<float> data; // NCHW layout.

    std::size_t offset(int n, int c, int y, int x) const;
    float at(int n, int c, int y, int x) const;
    void set(int n, int c, int y, int x, float value);
    bool validate(std::string* error = nullptr) const;
};

class ObservationBuilder {
public:
    explicit ObservationBuilder(ObservationSpec spec);

    const ObservationSpec& spec() const { return spec_; }
    ObservationBatch build(const MapAdapter& map,
                           const std::vector<AgentLocalState>& agents,
                           const std::vector<GuidanceField>& guidance_fields) const;

    static ObservationSpec paperV1Spec(int radius);
    static ObservationSpec lorrV2Spec(int radius);

private:
    void setCommonChannels(ObservationBatch& batch,
                           int agent_index,
                           const MapAdapter& map,
                           const std::vector<AgentLocalState>& agents,
                           const GuidanceField& guidance) const;
    void setLorrV2Channels(ObservationBatch& batch,
                           int agent_index,
                           const MapAdapter& map,
                           const AgentLocalState& agent,
                           const std::vector<AgentLocalState>& agents) const;

    ObservationSpec spec_;
};

} // namespace sillm
