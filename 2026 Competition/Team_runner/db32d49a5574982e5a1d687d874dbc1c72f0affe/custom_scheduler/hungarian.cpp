#include "hungarian.h"

#include <cstddef>

namespace Hungarian {

std::vector<int> DoHungarian(const std::vector<std::vector<int>>& cost_matrix)
{
    const int rows = static_cast<int>(cost_matrix.size()) - 1;
    if (rows <= 0)
    {
        return {};
    }

    const int cols = static_cast<int>(cost_matrix.front().size()) - 1;
    std::vector<int> u(rows + 1, 0);
    std::vector<int> v(cols + 1, 0);
    std::vector<int> p(cols + 1, 0);
    std::vector<int> way(cols + 1, 0);

    for (int row = 1; row <= rows; ++row)
    {
        p[0] = row;
        int col0 = 0;
        std::vector<int> minv(cols + 1, INF);
        std::vector<char> used(cols + 1, false);

        do
        {
            used[col0] = true;
            const int row0 = p[col0];
            int delta = INF;
            int col1 = 0;

            for (int col = 1; col <= cols; ++col)
            {
                if (used[col])
                {
                    continue;
                }

                const int current = cost_matrix[row0][col] - u[row0] - v[col];
                if (current < minv[col])
                {
                    minv[col] = current;
                    way[col] = col0;
                }
                if (minv[col] < delta)
                {
                    delta = minv[col];
                    col1 = col;
                }
            }

            for (int col = 0; col <= cols; ++col)
            {
                if (used[col])
                {
                    u[p[col]] += delta;
                    v[col] -= delta;
                }
                else
                {
                    minv[col] -= delta;
                }
            }
            col0 = col1;
        } while (p[col0] != 0);

        do
        {
            const int col1 = way[col0];
            p[col0] = p[col1];
            col0 = col1;
        } while (col0 != 0);
    }

    std::vector<int> assignment(rows + 1, -1);
    for (int col = 1; col <= cols; ++col)
    {
        assignment[p[col]] = col;
    }
    return assignment;
}

bool CheckIfAssignmentCorrect(const std::vector<std::vector<int>>& cost_matrix,
                              const std::vector<int>& assignment)
{
    for (std::size_t row = 1; row < assignment.size(); ++row)
    {
        if (assignment[row] > 0 && cost_matrix[row][assignment[row]] >= FORBID)
        {
            return false;
        }
    }
    return true;
}

} // namespace Hungarian
