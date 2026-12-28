#include "mastLink/protocol.hpp"

#include <string.h>

#include <cmath>

static bool arePointsValid(const Point* points, int count, int maxCount) {
    if (count > maxCount) {
        return false;
    }
    for (int i = 0; i < count; i++) {
        if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y)) {
            return false;
        }
    }
    return true;
}

static bool areStonesValid(const StoneMessage* stones, int count, int maxCount) {
    if (count > maxCount) {
        return false;
    }
    for (int i = 0; i < count; i++) {
        const StoneMessage& stone = stones[i];
        bool isPoseFinite =
            std::isfinite(stone.pose.x) && std::isfinite(stone.pose.y) && std::isfinite(stone.pose.theta);
        bool isSizeFinite = std::isfinite(stone.length) && std::isfinite(stone.width);
        if (!isPoseFinite || !isSizeFinite) {
            return false;
        }
    }
    return true;
}

static std::vector<Square> toSquares(const Point* points, int count, float length) {
    std::vector<Square> squares;
    for (int i = 0; i < count; i++) {
        Square square;
        square.center = points[i];
        square.length = length;
        squares.push_back(square);
    }
    return squares;
}

bool decodeStart(const uint8_t* bytes, size_t size, StartMessage* message) {
    StartMessage decoded;
    if (size != sizeof(decoded)) {
        return false;
    }
    memcpy(&decoded, bytes, sizeof(decoded));
    if (decoded.version != MAST_PROTOCOL_VERSION || decoded.type != MessageType::Start) {
        return false;
    }
    if (decoded.team != Team::Blue && decoded.team != Team::Yellow) {
        return false;
    }
    *message = decoded;
    return true;
}

bool decodeTable(const uint8_t* bytes, size_t size, TableMessage* message) {
    TableMessage decoded;
    if (size != sizeof(decoded)) {
        return false;
    }
    memcpy(&decoded, bytes, sizeof(decoded));
    if (decoded.version != MAST_PROTOCOL_VERSION || decoded.type != MessageType::Table) {
        return false;
    }
    if (!arePointsValid(decoded.allyMainRobots, decoded.allyMainRobotCount, MAX_MAIN_ROBOTS)) {
        return false;
    }
    if (!arePointsValid(decoded.allyPamis, decoded.allyPamiCount, MAX_ALLY_PAMIS)) {
        return false;
    }
    if (!arePointsValid(decoded.opponents, decoded.opponentCount, MAX_MAIN_ROBOTS)) {
        return false;
    }
    if (!areStonesValid(decoded.stones, decoded.stoneCount, MAX_STONES)) {
        return false;
    }
    *message = decoded;
    return true;
}

void publishTable(const TableMessage& message, TableState& table) {
    table.allies.mainRobots.set(toSquares(message.allyMainRobots, message.allyMainRobotCount, MAIN_ROBOT_LENGTH));
    table.allies.pamis.set(toSquares(message.allyPamis, message.allyPamiCount, PAMI_LENGTH));
    table.opponents.mainRobots.set(toSquares(message.opponents, message.opponentCount, MAIN_ROBOT_LENGTH));

    std::vector<Stone> stones;
    for (int i = 0; i < message.stoneCount; i++) {
        const StoneMessage& received = message.stones[i];
        Stone stone;
        stone.center = {received.pose.x, received.pose.y};
        stone.theta = received.pose.theta;
        stone.length = received.length;
        stone.width = received.width;
        stones.push_back(stone);
    }
    table.stones.set(stones);
}
