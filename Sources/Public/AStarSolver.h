#pragma once
#include <vector>
#include "../Private/Node.h"
#include<deque>
class Grid;

class AStarSolver {
public:
    static std::vector<PathNode> SolveGrid(const Grid& _Grid, Coord Start, Coord Target);

    struct NodePair
    {
        size_t index;
        float Fweight;
        size_t gridIndex;
    };

    struct NodeQueue
    {
    public:
        void Insert(const NodePair& pair)
        {
            for (auto it = m_nodes.begin(); it != m_nodes.end(); ++it)
            {
                if (pair.Fweight < it->Fweight)
                {
                    m_nodes.insert(it, pair);
                    return;
                }
            }
            m_nodes.push_back(pair);
        }
        bool Empty() const
        {
            return m_nodes.empty();
        }
        NodePair Pop()
        {
            auto first = m_nodes.front();
            m_nodes.pop_front();
            return first;
        }
    private:
        std::deque<NodePair> m_nodes;
    };

};