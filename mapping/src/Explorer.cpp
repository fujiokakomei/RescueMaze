#include "Explorer.hpp"

namespace rcj_maze
{

namespace
{

// 隣の未探索タイルを選ぶ順番（右手法）
constexpr int kRightHandOrder[4] = {kRight, kFront, kLeft, kBack};

} // namespace

SearchResult Explorer::makeResult(const RobotPose &robotPose, const Step &step)
{
    SearchResult result;
    result.absoluteDirection = robotPose.dir;
    result.nextFloor = robotPose.floor;
    result.nextX = robotPose.x;
    result.nextY = robotPose.y;

    if (!step.valid)
    {
        return result;
    }

    result.finished = false;
    result.move = static_cast<SearchMove>(absoluteToRelative(robotPose.dir, step.dir));
    result.nextIsSlope = step.slope;
    result.slopeTiles = step.slopeTiles;
    result.slopeKind = step.slopeKind;
    result.absoluteDirection = step.dir;
    result.nextFloor = step.to.floor;
    result.nextX = step.to.x;
    result.nextY = step.to.y;
    return result;
}

SearchResult Explorer::decideNextMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                      const std::array<bool, 4> &walls) const
{
    mazeMapper.updateMap(robotPose, walls);
    const FloorPosition here = robotPose.position();

    // 地図に空きがなければ、ここで探索をやめて帰る
    if (!mazeMapper.canExplore())
    {
        return makeResult(robotPose, Step());
    }

    // 1. 隣の未探索タイル（地図の壁 = 今読んだ壁）
    for (int relative : kRightHandOrder)
    {
        const Step step = mazeMapper.stepFrom(here, relativeToAbsolute(robotPose.dir, relative));
        if (step.valid && mazeMapper.isUnexplored(step.to))
        {
            return makeResult(robotPose, step);
        }
    }

    // 2. 一番近い未探索タイルへ。3. 見つからなければ finished
    return makeResult(robotPose, mazeMapper.nextStepToUnexplored(here));
}

SearchResult Explorer::decideReturnMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                        const FloorPosition &home) const
{
    return makeResult(robotPose, mazeMapper.nextStepTo(robotPose.position(), home));
}

} // namespace rcj_maze
