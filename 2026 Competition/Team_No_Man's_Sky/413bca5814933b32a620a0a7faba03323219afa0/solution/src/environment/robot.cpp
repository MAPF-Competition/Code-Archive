#include <environment/robot.hpp>

#include <environment/graph.hpp>
#include <utils/assert.hpp>
#include <utils/tools.hpp>


namespace straple {

bool Robot::is_disable() const {
    return priority == -1;
}

bool Robot::in_forward_primitive() const {
    return move_phase == ActionType::FORWARD && primitive_duration > 0 && primitive_progress > 0 &&
           primitive_progress < primitive_duration;
}

bool Robot::in_rotation_primitive() const {
    return (move_phase == ActionType::ROTATE || move_phase == ActionType::COUNTER_ROTATE) &&
           primitive_duration > 0 && primitive_progress > 0 &&
           primitive_progress < primitive_duration;
}

bool Robot::in_clockwise_rotation_primitive() const {
    return move_phase == ActionType::ROTATE && primitive_duration > 0 && primitive_progress > 0 &&
           primitive_progress < primitive_duration;
}

bool Robot::in_counter_rotation_primitive() const {
    return move_phase == ActionType::COUNTER_ROTATE && primitive_duration > 0 && primitive_progress > 0 &&
           primitive_progress < primitive_duration;
}

Robots::Robots(uint32_t robots_num) : robots(robots_num) {
}

Robot &Robots::operator[](uint32_t index) {
    ASSERT(index < robots.size(), 194, "invalid index");
    return robots[index];
}

const Robot &Robots::operator[](uint32_t index) const {
    ASSERT(index < robots.size(), 195, "invalid index");
    return robots[index];
}

uint32_t Robots::size() const {
    return robots.size();
}

std::istream &operator>>(std::istream &input, Robots &robots) {
    ASSERT(input, 196, "invalid input");
    std::string line;
    std::getline(input, line);
    ASSERT(line == "agent id,row,col", 197, "invalid header");
    uint32_t expected_id = 0;
    while (std::getline(input, line)) {
        auto strs = split(line, ',');
        ASSERT(strs.size() == 3, 198, "invalid csv line");
        const uint32_t id = std::stoll(strs[0]);
        const uint32_t row = std::stoll(strs[1]);
        const uint32_t col = std::stoll(strs[2]);
        ASSERT(id == expected_id, 199, "invalid id");

        Robot robot;
        robot.pos = Position(row, col, 0);
        robot.node = get_graph().get_node(robot.pos);
        robots.robots.push_back(robot);
        expected_id++;
    }
    return input;
}

} // namespace straple
