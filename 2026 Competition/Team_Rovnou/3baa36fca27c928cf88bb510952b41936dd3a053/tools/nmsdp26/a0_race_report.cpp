#include "../../src/dp_fork/a0_fixed_boundary_race.h"

#include <array>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

namespace A0Race = DPFork::A0Race;

constexpr std::size_t kLegacyCohortColumns = 3;
constexpr std::size_t kEnrichedCohortColumns = 5;
constexpr std::size_t kOutcomeColumns = 12;

struct Arguments {
    std::filesystem::path cohort;
    std::filesystem::path outcomes;
    std::string calibration_futures;
    std::string holdout_futures;
    std::filesystem::path report_out;
    std::filesystem::path holdout_cohort_out;
};

struct CohortRow {
    A0Race::CandidateIdentity identity;
    std::string raw;
};

std::vector<std::string> split(std::string_view text, char separator) {
    std::vector<std::string> fields;
    std::size_t begin = 0;
    while (begin <= text.size()) {
        const std::size_t end = text.find(separator, begin);
        fields.emplace_back(text.substr(
            begin, end == std::string_view::npos ? text.size() - begin
                                                 : end - begin));
        if (end == std::string_view::npos) break;
        begin = end + 1;
    }
    return fields;
}

template <typename Integer>
Integer parse_integer(std::string_view raw, std::string_view label) {
    Integer value{};
    const char* begin = raw.data();
    const char* end = begin + raw.size();
    const auto parsed = std::from_chars(begin, end, value);
    if (raw.empty() || parsed.ec != std::errc{} || parsed.ptr != end) {
        throw std::runtime_error(std::string(label) + " is not an integer");
    }
    return value;
}

std::vector<std::string> read_lines(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open " + path.string());
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(input, line)) {
        if (!line.empty()) lines.push_back(line);
    }
    if (!input.eof()) throw std::runtime_error("cannot read " + path.string());
    return lines;
}

A0Race::CandidateRole parse_role(std::string_view raw) {
    if (raw == "production") return A0Race::CandidateRole::kProduction;
    if (raw == "generated") return A0Race::CandidateRole::kGenerated;
    if (raw == "negative") return A0Race::CandidateRole::kNegativeControl;
    throw std::runtime_error("unsupported cohort role");
}

std::vector<CohortRow> parse_cohort(const std::filesystem::path& path) {
    std::vector<CohortRow> cohort;
    for (const std::string& line : read_lines(path)) {
        const std::vector<std::string> fields = split(line, '\t');
        if (fields.size() != kLegacyCohortColumns &&
            fields.size() != kEnrichedCohortColumns) {
            throw std::runtime_error("cohort row has invalid column count");
        }
        cohort.push_back({
            {parse_integer<int>(fields[0], "cohort id"),
             parse_integer<int>(fields[1], "source id"),
             parse_role(fields[2])},
            line});
    }
    return cohort;
}

A0Race::Outcome parse_outcome(const std::string& line) {
    const std::vector<std::string> fields = split(line, '\t');
    if (fields.size() != kOutcomeColumns) {
        throw std::runtime_error("outcome row has invalid column count");
    }
    const int exact = parse_integer<int>(fields[4], "exact boundary");
    const int executed = parse_integer<int>(fields[5], "prefix executed");
    if ((exact != 0 && exact != 1) || (executed != 0 && executed != 1)) {
        throw std::runtime_error("outcome booleans must be zero or one");
    }
    return {
        parse_integer<int>(fields[0], "outcome cohort id"),
        parse_integer<std::uint64_t>(fields[1], "future id"),
        parse_integer<int>(fields[2], "final tasks"),
        parse_integer<std::int64_t>(fields[3], "completion area"),
        exact == 1,
        executed == 1,
        parse_integer<std::uint64_t>(fields[6], "boundary digest"),
        parse_integer<int>(fields[7], "outcome source id"),
        parse_integer<std::uint64_t>(fields[8], "prefix digest"),
        parse_integer<std::int64_t>(fields[9], "generator score"),
        parse_integer<int>(fields[10], "generator rank"),
        parse_integer<std::uint64_t>(fields[11], "evaluation time")};
}

std::vector<A0Race::Outcome> parse_outcomes(
        const std::filesystem::path& path) {
    std::vector<A0Race::Outcome> outcomes;
    for (const std::string& line : read_lines(path)) {
        outcomes.push_back(parse_outcome(line));
    }
    return outcomes;
}

std::vector<std::uint64_t> parse_futures(std::string_view raw) {
    std::vector<std::uint64_t> futures;
    for (const std::string& field : split(raw, ',')) {
        futures.push_back(parse_integer<std::uint64_t>(field, "future id"));
    }
    return futures;
}

Arguments parse_arguments(int argc, char** argv) {
    if (argc % 2 == 0) throw std::runtime_error("arguments require values");
    std::map<std::string, std::string> values;
    for (int index = 1; index < argc; index += 2) {
        if (!values.emplace(argv[index], argv[index + 1]).second) {
            throw std::runtime_error("duplicate argument");
        }
    }
    const std::array<const char*, 6> required{
        "--cohort", "--outcomes", "--calibration-futures",
        "--holdout-futures", "--report-out", "--holdout-cohort-out"};
    for (const char* name : required) {
        if (values.find(name) == values.end()) {
            throw std::runtime_error(std::string("missing ") + name);
        }
    }
    if (values.size() != required.size()) {
        throw std::runtime_error("unsupported argument");
    }
    return {values["--cohort"], values["--outcomes"],
            values["--calibration-futures"], values["--holdout-futures"],
            values["--report-out"], values["--holdout-cohort-out"]};
}

std::vector<A0Race::CandidateIdentity> identities(
        const std::vector<CohortRow>& rows) {
    std::vector<A0Race::CandidateIdentity> result;
    for (const CohortRow& row : rows) result.push_back(row.identity);
    return result;
}

const CohortRow& find_cohort_row(const std::vector<CohortRow>& rows,
                                 int cohort_id) {
    for (const CohortRow& row : rows) {
        if (row.identity.cohort_id == cohort_id) return row;
    }
    throw std::runtime_error("selected cohort id is missing");
}

void write_report(const std::filesystem::path& path,
                  const A0Race::RaceReport& report) {
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot create " + path.string());
    output << "meta\tvalid\t1\n"
           << "meta\thindsight_task_uplift\t"
           << report.hindsight_task_uplift << '\n'
           << "meta\tbest_fixed_cohort_id\t"
           << report.best_fixed.cohort_id << '\n';
    for (const A0Race::CandidateSummary& item : report.fixed_summaries) {
        output << "candidate\t" << item.cohort_id << '\t' << item.wins << '\t'
               << item.ties << '\t' << item.losses << '\t'
               << item.lower_quartile_delta << '\t' << item.worst_delta
               << '\t' << item.task_delta_sum << '\t' << item.area_delta_sum
               << '\n';
    }
    for (const A0Race::HindsightWinner& item : report.hindsight_winners) {
        output << "hindsight\t" << item.future_id << '\t' << item.cohort_id
               << '\t' << item.task_uplift << '\t' << item.area_uplift << '\n';
    }
    if (!output) throw std::runtime_error("cannot write " + path.string());
}

void write_holdout(const std::filesystem::path& path,
                   const std::vector<CohortRow>& cohort,
                   const std::vector<int>& selected) {
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot create " + path.string());
    for (int cohort_id : selected) {
        output << find_cohort_row(cohort, cohort_id).raw << '\n';
    }
    if (!output) throw std::runtime_error("cannot write " + path.string());
}

int run(int argc, char** argv) {
    const Arguments args = parse_arguments(argc, argv);
    const std::vector<CohortRow> cohort_rows = parse_cohort(args.cohort);
    const std::vector<A0Race::CandidateIdentity> cohort =
        identities(cohort_rows);
    const std::vector<A0Race::Outcome> outcomes =
        parse_outcomes(args.outcomes);
    const A0Race::FutureSplit split{
        parse_futures(args.calibration_futures),
        parse_futures(args.holdout_futures)};
    const A0Race::RaceReport report = A0Race::analyze_fixed_boundary(
        cohort, split.calibration, outcomes);
    const auto selected = A0Race::select_holdout_cohort(
        cohort, split, outcomes);
    if (!report.valid || !selected.has_value()) {
        throw std::runtime_error("invalid calibration matrix");
    }
    write_report(args.report_out, report);
    write_holdout(args.holdout_cohort_out, cohort_rows, *selected);
    std::cout << "report=" << args.report_out << '\n'
              << "holdout_cohort=" << args.holdout_cohort_out << '\n';
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "a0_race_report: FAIL: " << error.what() << '\n';
        return 1;
    }
}
