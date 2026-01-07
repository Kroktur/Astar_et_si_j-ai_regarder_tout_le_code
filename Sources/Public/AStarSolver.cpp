#include "AStarSolver.h"
#include <algorithm>
#include "../Private/Grid.h"
#include<stdexcept>
#include<optional>
#include <iostream>
#include <map>
std::vector<PathNode> AStarSolver::SolveGrid(const Grid& _Grid, Coord Start, Coord Target) {
    std::vector<PathNode> ResultPath = {};
	    auto getNeighborIndex = [&](int raw , int col)
	        {
	            std::vector<size_t> result;
	            
	            if (raw - 1 >= 0)
	                result.push_back((raw - 1) * _Grid.SizeX + col);
	            if (raw + 1 < _Grid.SizeY)
	                result.push_back((raw + 1) * _Grid.SizeX + col);
	            if (col - 1 >= 0)
	                result.push_back(raw  * _Grid.SizeX + col - 1);
	            if (col + 1 < _Grid.SizeX)
	                result.push_back(raw * _Grid.SizeX + col + 1);
	            return result;
	        };
    auto getNode = [&](int raw, int col)
        {
            return _Grid[raw * _Grid.SizeX + col];
        };
    auto isEqual = [](const Node& node,const Coord& coord)
        {
            return node.X() == coord.X && node.Y() == coord.Y;
        };
    auto G = [&](const Node& node)
        {
            return NodeUtils::Distance(Start, node);
        };
    auto H = [&](const Node& node)
        {
            return NodeUtils::Distance(node, Target);
        };
    // trouver le neud de départ
    const size_t size = _Grid.SizeX * _Grid.SizeY;

    std::vector<PathNode> allNodes;
    std::map<int, bool> visitedCell;
    PathNode StartNode;
    bool foundStart = false;
    size_t gridIndex;
    for (size_t i = 0; i < _Grid.SizeY; ++i)
    {
        for (size_t j = 0; j < _Grid.SizeX; ++j)
        {
            auto node = getNode(i, j);
            if (isEqual(node, Start))
            {
                StartNode = PathNode(node,G(node), H(node), -1);
                gridIndex = i * _Grid.SizeX + j;
                foundStart = true;
                visitedCell[gridIndex] = true;
                
                break;
            }
        }
        if (foundStart)
            break;
    }
    if (!foundStart)
        throw std::out_of_range(" error startNode not found");
    // calcul Astar



    NodeQueue openQueue;
    allNodes.push_back(StartNode);
    openQueue.Insert(NodePair(0,StartNode.GetFWeight(), gridIndex));
    visitedCell[gridIndex] = true;
    std::optional<int> lastNode;
    while (!openQueue.Empty() && lastNode.has_value() == false)
    {
        auto currentQueueNode = openQueue.Pop();
        size_t currentIndex = currentQueueNode.index;
        PathNode currentNode = allNodes[currentIndex];
        if (isEqual(currentNode, Target))
        {
            lastNode = currentIndex;
        }
        else
        {
            int raw = currentQueueNode.gridIndex / _Grid.SizeX;
            int col = currentQueueNode.gridIndex % _Grid.SizeX;
            if (raw != currentNode.Y())
                throw;
            if (col != currentNode.X())
                throw;
            std::vector<size_t> NeighborIndex = getNeighborIndex(currentNode.Y(), currentNode.X());
            for (auto neighB : NeighborIndex)
            {
                auto it = std::find_if(allNodes.begin(), allNodes.end(), [&](const PathNode& node)
                {
                        return node.X() == _Grid[neighB].X() && node.Y() == _Grid[neighB].Y();
                });
                if (it != allNodes.end())
                    continue;
                auto node = _Grid[neighB];
                float g = G(node);
                float h = H(node);
                allNodes.push_back(PathNode(node, g, h, currentIndex));

                openQueue.Insert(NodePair(allNodes.size() - 1, g + h, neighB));
                visitedCell[neighB] = true;
            }
        }

    }
    if (!lastNode.has_value())
        throw std::runtime_error("no track found");

    bool end = false;
    PathNode current = allNodes[lastNode.value()];
    while (!end)
    {
        ResultPath.insert(ResultPath.begin(), current);
        current = allNodes[current.ParentIndex];
        if(current == StartNode)
            end = true;
    }


    

   
    
    return ResultPath;
}
