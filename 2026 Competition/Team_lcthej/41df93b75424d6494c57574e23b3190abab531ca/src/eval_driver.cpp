#include "CompetitionSystem.h"
#include "Evaluation.h"
#include "nlohmann/json.hpp"

#include <climits>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <signal.h>
#include <stdexcept>
#include <string>

using json = nlohmann::json;

namespace {

template <typename T>
T eval_read_param_json(nlohmann::json& data, const std::string& name)
{
    if (!data.contains(name))
    {
        std::cerr << "missing property " << name << " in the input JSON." << std::endl;
        exit(1);
    }
    try { return data[name].get<T>(); }
    catch(const nlohmann::json::type_error& error)
    {
        std::cerr << "Incorrect input JSON format for " << name << std::endl;
        std::cerr << "Message: " << error.what() << std::endl;
        exit(1);
    }
}

template <typename T>
T eval_read_param_json(nlohmann::json& data, const std::string& name, T default_value)
{
    if (!data.contains(name)) return default_value;
    try { return data[name].get<T>(); }
    catch(const nlohmann::json::type_error& error)
    {
        std::cerr << "Incorrect input JSON format for " << name << std::endl;
        std::cerr << "Message: " << error.what() << std::endl;
        exit(1);
    }
}

template <typename T>
T eval_read_required_json_param(const nlohmann::json& data, const std::string& name, const std::string& parent_name)
{
    if (!data.contains(name)) throw std::invalid_argument("Missing required property " + parent_name + "." + name);
    try { return data.at(name).get<T>(); }
    catch (const nlohmann::json::type_error& error)
    {
        throw std::invalid_argument("Incorrect type for " + parent_name + "." + name + ": " + std::string(error.what()));
    }
}

DelayConfig eval_parse_delay_config(const nlohmann::json& data)
{
    if (!data.contains("delayConfig") || !data.at("delayConfig").is_object())
        throw std::invalid_argument("Missing required object delayConfig in the input JSON");
    const auto& delay_json = data.at("delayConfig");
    DelayConfig config;
    config.seed = eval_read_required_json_param<unsigned int>(delay_json, "seed", "delayConfig");
    config.minDelay = eval_read_required_json_param<int>(delay_json, "minDelay", "delayConfig");
    config.maxDelay = eval_read_required_json_param<int>(delay_json, "maxDelay", "delayConfig");
    const std::string event_model = eval_read_required_json_param<std::string>(delay_json, "eventModel", "delayConfig");
    if (event_model == "bernoulli") config.eventModel = DelayConfig::EventModel::Bernoulli;
    else if (event_model == "poisson") config.eventModel = DelayConfig::EventModel::Poisson;
    else throw std::invalid_argument("delayConfig.eventModel must be either 'bernoulli' or 'poisson'");
    config.pDelay = eval_read_required_json_param<double>(delay_json, "pDelay", "delayConfig");
    const std::string duration_model = eval_read_required_json_param<std::string>(delay_json, "durationModel", "delayConfig");
    if (duration_model == "uniform") config.durationModel = DelayConfig::DurationModel::Uniform;
    else if (duration_model == "gaussian") config.durationModel = DelayConfig::DurationModel::Gaussian;
    else throw std::invalid_argument("delayConfig.durationModel must be either 'uniform' or 'gaussian'");
    config.gaussMeanRatio = eval_read_required_json_param<double>(delay_json, "gaussMeanRatio", "delayConfig");
    config.gaussStdRatio = eval_read_required_json_param<double>(delay_json, "gaussStdRatio", "delayConfig");
    return config;
}

} // namespace

struct Options
{
    int actionMoveTimeLimit = 100;
    int outputScreen = 1;
    int logDetailLevel = 1;
    std::string fileStoragePath = "";
    std::string inputFile = "";
    std::string logFile = "";
    int initialPlanTimeLimit = 1000;
    std::string output = "./output.json";
    bool prettyPrintJson = false;
    int preprocessTimeLimit = 30000;
    bool disableStagedActionValidation = false;
    int simulationTime = 5000;
    std::string taskTrendFile = "";
    int taskTrendInterval = 100;
    int planCommTimeLimit = 1000;
    int outputActionWindow = 1000;
    int executorProcessPlanTimeLimit = 100;
};

Options opts;
std::unique_ptr<BaseSystem> system_ptr;

static void print_help()
{
    std::cout
        << "Allowed options:\n"
        << "  --help                                      produce help message\n"
        << "  --actionMoveTimeLimit,-a <int>             time limit for one action (ms)\n"
        << "  --outputScreen,-c <int>                    output detail level\n"
        << "  --logDetailLevel,-d <int>                  1=info, 2=warning+fatal, 3=fatal\n"
        << "  --fileStoragePath,-f <path>                large file storage path\n"
        << "  --inputFile,-i <file>                      input file name (required)\n"
        << "  --logFile,-l <file>                        redirect logs to file\n"
        << "  --initialPlanTimeLimit,-n <int>            initial planner time limit (ms)\n"
        << "  --output,-o <file>                         output JSON file\n"
        << "  --prettyPrintJson [true|false]             pretty-print output JSON\n"
        << "  --preprocessTimeLimit,-p <int>             preprocessing time limit (ms)\n"
        << "  --disableStagedActionValidation            disable staged-action validation\n"
        << "  --simulationTime,-s <int>                  simulation ticks\n"
        << "  --taskTrendFile <file>                     write task-finish trend snapshots\n"
        << "  --taskTrendInterval <int>                  task trend interval\n"
        << "  --planCommTimeLimit,-t <int>               planner communication time limit (ms)\n"
        << "  --outputActionWindow,-w <int>              action output window\n"
        << "  --executorProcessPlanTimeLimit,-x <int>    executor process-plan time limit (ms)\n";
}

static bool is_bool_flag(const std::string& key)
{
    return key == "prettyPrintJson" || key == "disableStagedActionValidation";
}

static std::string canonical_key(const std::string& arg)
{
    static const std::map<std::string, std::string> short_to_long = {
        {"-a", "actionMoveTimeLimit"}, {"-c", "outputScreen"},
        {"-d", "logDetailLevel"}, {"-f", "fileStoragePath"},
        {"-i", "inputFile"}, {"-l", "logFile"},
        {"-n", "initialPlanTimeLimit"}, {"-o", "output"},
        {"-p", "preprocessTimeLimit"}, {"-s", "simulationTime"},
        {"-t", "planCommTimeLimit"}, {"-w", "outputActionWindow"},
        {"-x", "executorProcessPlanTimeLimit"}
    };
    if (arg.rfind("--", 0) == 0) return arg.substr(2);
    auto it = short_to_long.find(arg);
    if (it != short_to_long.end()) return it->second;
    return "";
}

static void set_option(const std::string& key, const std::string& value)
{
    if (key == "actionMoveTimeLimit") opts.actionMoveTimeLimit = std::stoi(value);
    else if (key == "outputScreen") opts.outputScreen = std::stoi(value);
    else if (key == "logDetailLevel") opts.logDetailLevel = std::stoi(value);
    else if (key == "fileStoragePath") opts.fileStoragePath = value;
    else if (key == "inputFile") opts.inputFile = value;
    else if (key == "logFile") opts.logFile = value;
    else if (key == "initialPlanTimeLimit") opts.initialPlanTimeLimit = std::stoi(value);
    else if (key == "output") opts.output = value;
    else if (key == "prettyPrintJson") opts.prettyPrintJson = (value == "true" || value == "1");
    else if (key == "preprocessTimeLimit") opts.preprocessTimeLimit = std::stoi(value);
    else if (key == "disableStagedActionValidation") opts.disableStagedActionValidation = (value == "true" || value == "1");
    else if (key == "simulationTime") opts.simulationTime = std::stoi(value);
    else if (key == "taskTrendFile") opts.taskTrendFile = value;
    else if (key == "taskTrendInterval") opts.taskTrendInterval = std::stoi(value);
    else if (key == "planCommTimeLimit") opts.planCommTimeLimit = std::stoi(value);
    else if (key == "outputActionWindow") opts.outputActionWindow = std::stoi(value);
    else if (key == "executorProcessPlanTimeLimit") opts.executorProcessPlanTimeLimit = std::stoi(value);
    else if (key == "plannerPython" || key == "schedulerPython" || key == "executorPython")
    {
        if (value == "true" || value == "1")
            throw std::invalid_argument("Python component flags are unavailable in this C++ evaluation build");
    }
    else throw std::invalid_argument("Unknown option: " + key);
}

static bool parse_args(int argc, char** argv)
{
    for (int i = 1; i < argc; ++i)
    {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") { print_help(); return false; }
        std::string key, value;
        auto eq = arg.find('=');
        if (eq != std::string::npos && arg.rfind("--", 0) == 0)
        {
            key = arg.substr(2, eq - 2);
            value = arg.substr(eq + 1);
        }
        else
        {
            key = canonical_key(arg);
            if (key.empty()) throw std::invalid_argument("Unknown argument: " + arg);
            if (is_bool_flag(key))
            {
                if (i + 1 < argc)
                {
                    std::string nxt = argv[i + 1];
                    if (nxt == "true" || nxt == "false" || nxt == "1" || nxt == "0")
                        value = argv[++i];
                    else
                        value = "true";
                }
                else value = "true";
            }
            else
            {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value for option: " + arg);
                value = argv[++i];
            }
        }
        set_option(key, value);
    }
    if (opts.inputFile.empty()) throw std::invalid_argument("--inputFile is required");
    return true;
}

void sigint_handler(int)
{
    fprintf(stdout, "stop the simulation...\n");
    if (system_ptr) system_ptr->saveResults(opts.output, opts.outputScreen, opts.prettyPrintJson);
    _exit(0);
}

int main(int argc, char **argv)
{
    try { if (!parse_args(argc, argv)) return 1; }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        print_help();
        return 1;
    }

    std::filesystem::path p(opts.inputFile);
    std::filesystem::path dir = p.parent_path();
    std::string base_folder = dir.string();
    if (!base_folder.empty() && base_folder.back() != '/') base_folder += "/";

    int log_level = opts.logDetailLevel;
    if (log_level <= 1) log_level = 2;
    else if (log_level == 2) log_level = 3;
    else log_level = 5;

    Logger *logger = new Logger(opts.logFile, log_level);

    std::filesystem::path filepath(opts.output);
    if (!filepath.parent_path().string().empty() && !std::filesystem::is_directory(filepath.parent_path()))
    {
        logger->log_fatal("output directory does not exist",0);
        _exit(1);
    }

    Entry *planner = new Entry();
    Executor *executor = new Executor();

    json data;
    std::ifstream f(opts.inputFile);
    try { data = json::parse(f); }
    catch (json::parse_error& error)
    {
        std::cerr << "Failed to load " << opts.inputFile << std::endl;
        std::cerr << "Message: " << error.what() << std::endl;
        exit(1);
    }

    auto map_path = eval_read_param_json<std::string>(data, "mapFile");
    Grid grid(base_folder + map_path);

    planner->env->map_name = map_path.substr(map_path.find_last_of("/") + 1);
    executor->env->map_name = planner->env->map_name;

    string file_storage_path = opts.fileStoragePath;
    if (file_storage_path=="")
    {
      char const* tmp = getenv("LORR_LARGE_FILE_STORAGE_PATH");
      if (tmp != nullptr) file_storage_path = string(tmp);
    }
    if (file_storage_path!="" && !std::filesystem::exists(file_storage_path))
        logger->log_warning("fileStoragePath (" + file_storage_path + ") is not valid");

    planner->env->file_storage_path = file_storage_path;
    executor->env->file_storage_path = file_storage_path;

    float agent_size = eval_read_param_json<float>(data, "agentSize", 1.0f);
    if (agent_size <= 0.0f) throw std::invalid_argument("agentSize should be a positive number");

    ActionModelWithRotate *model = new ActionModelWithRotate(grid, agent_size);
    model->set_logger(logger);

    int team_size = eval_read_param_json<int>(data, "teamSize");
    DelayConfig delay_config = eval_parse_delay_config(data);

    const std::string delay_event_distribution =
        delay_config.eventModel == DelayConfig::EventModel::Bernoulli ? "bernoulli" : "poisson";
    const std::string delay_time_distribution =
        delay_config.durationModel == DelayConfig::DurationModel::Uniform ? "uniform" : "gaussian";

    planner->env->delay_event_distribution = delay_event_distribution;
    planner->env->delay_time_distribution = delay_time_distribution;
    executor->env->delay_event_distribution = delay_event_distribution;
    executor->env->delay_time_distribution = delay_time_distribution;

    std::vector<int> agents = read_int_vec(base_folder + eval_read_param_json<std::string>(data, "agentFile"), team_size);
    std::vector<list<int>> tasks = read_int_vec(base_folder + eval_read_param_json<std::string>(data, "taskFile"));
    if (agents.size() > tasks.size()) logger->log_warning("Not enough tasks for robots (number of tasks < team size)");

    system_ptr = std::make_unique<BaseSystem>(grid, planner, executor, agents, tasks, model, eval_read_param_json<int>(data, "agentCounter", 10));
    system_ptr->set_logger(logger);
    if (opts.taskTrendInterval <= 0)
    {
        logger->log_fatal("taskTrendInterval must be a positive integer", 0);
        _exit(1);
    }
    system_ptr->set_task_trend_output(opts.taskTrendFile, opts.taskTrendInterval);
    system_ptr->set_plan_time_limit(opts.initialPlanTimeLimit,opts.planCommTimeLimit,opts.actionMoveTimeLimit,opts.executorProcessPlanTimeLimit);
    system_ptr->set_preprocess_time_limit(opts.preprocessTimeLimit);
    system_ptr->set_staged_action_validation_enabled(!opts.disableStagedActionValidation);
    system_ptr->set_num_tasks_reveal(eval_read_param_json<float>(data, "numTasksReveal", 1));
    system_ptr->set_delay_generator(std::make_unique<DelayGenerator>(delay_config, team_size));

    signal(SIGINT, sigint_handler);
    system_ptr->simulate(opts.simulationTime,100);
    system_ptr->saveResults(opts.output, opts.outputScreen, opts.prettyPrintJson);

    delete model;
    delete logger;
    _exit(0);
}
