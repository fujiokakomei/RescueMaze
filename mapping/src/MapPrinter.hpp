#pragma once

// 地図を文字で表示する（デバッグ用）。書式は MazeSimulator.hpp の迷路と同じ。
// ヘッダだけでできているので、include しなければファームウェアの大きさは変わらない。
//
//   タイル: '^' '>' 'v' '<' ロボット, 'S' スタート, '.' 行った, '?' 地図にあるが行っていない,
//           '#' 黒, 'R' 赤, 'X' 障害物で通れない, 'B' 青, 'C' チェックポイント, '/' 坂, ' ' 地図にない
//   壁    : '-' '|'。地図にない・壁がないところは ' '

#include "Mapping.hpp"

namespace rcj_maze
{

// 1行できるごとに呼ばれる
using LineCallback = void (*)(const char *line, void *user);

namespace map_printer_detail
{

inline bool wallBetween(const MazeMapper &mazeMapper, int floor, int x, int y, Direction dir)
{
    const Cell *cell = mazeMapper.findCell(floor, x, y);
    if (cell != nullptr && cell->hasWall(dir))
    {
        return true;
    }
    const Cell *neighbor = mazeMapper.findCell(floor, x + deltaX(dir), y + deltaY(dir));
    return neighbor != nullptr && neighbor->hasWall(opposite(dir));
}

inline char tileChar(const MazeMapper &mazeMapper, int floor, int x, int y, const RobotPose *robot)
{
    if (robot != nullptr && robot->floor == floor && robot->x == x && robot->y == y)
    {
        return "^>v<"[robot->dir];
    }
    const Cell *cell = mazeMapper.findCell(floor, x, y);
    if (cell == nullptr)
    {
        return ' ';
    }
    if (cell->slope) return '/';
    if (cell->isBlack) return '#';
    if (cell->isRed) return 'R';
    if (cell->isBlocked) return 'X';
    if (cell->isBlue) return 'B';
    if (cell->isCheckpoint) return 'C';
    if (floor == 0 && x == 0 && y == 0) return 'S';
    return cell->visited ? '.' : '?';
}

} // namespace map_printer_detail

// floor の階の地図を、北を上にして1行ずつ emitLine に渡す。
// robot を渡すと、その位置に向きの矢印を書く
inline void printMap(const MazeMapper &mazeMapper, int floor, LineCallback emitLine, void *user = nullptr,
                     const RobotPose *robot = nullptr)
{
    using map_printer_detail::tileChar;
    using map_printer_detail::wallBetween;

    constexpr int kMaxWidth = 40; // 横に表示するタイル数の上限

    int minX = 127;
    int maxX = -128;
    int minY = 127;
    int maxY = -128;
    bool found = false;
    for (int i = 0; i < mazeMapper.cellCount(); i++)
    {
        const Cell &cell = mazeMapper.cellAt(i);
        if (cell.floor != floor)
        {
            continue;
        }
        found = true;
        if (cell.x < minX) minX = cell.x;
        if (cell.x > maxX) maxX = cell.x;
        if (cell.y < minY) minY = cell.y;
        if (cell.y > maxY) maxY = cell.y;
    }
    if (!found)
    {
        emitLine("(empty)", user);
        return;
    }
    if (maxX - minX + 1 > kMaxWidth)
    {
        maxX = minX + kMaxWidth - 1;
    }

    char line[2 * kMaxWidth + 2];
    const int width = 2 * (maxX - minX + 1) + 1;
    for (int y = maxY; y >= minY - 1; y--)
    {
        // y の北側の壁（y == minY - 1 のときは一番南の壁）
        const int wallY = y < minY ? minY : y;
        const Direction wallDir = y < minY ? SOUTH : NORTH;
        for (int x = minX; x <= maxX; x++)
        {
            const int column = 2 * (x - minX);
            line[column] = '+';
            line[column + 1] = wallBetween(mazeMapper, floor, x, wallY, wallDir) ? '-' : ' ';
        }
        line[width - 1] = '+';
        line[width] = '\0';
        emitLine(line, user);

        if (y < minY)
        {
            break;
        }

        for (int x = minX; x <= maxX; x++)
        {
            const int column = 2 * (x - minX);
            line[column] = wallBetween(mazeMapper, floor, x, y, WEST) ? '|' : ' ';
            line[column + 1] = tileChar(mazeMapper, floor, x, y, robot);
        }
        line[width - 1] = wallBetween(mazeMapper, floor, maxX, y, EAST) ? '|' : ' ';
        line[width] = '\0';
        emitLine(line, user);
    }
}

} // namespace rcj_maze
