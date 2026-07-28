#pragma once
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include "AABB.h"

class SpatialHash {
private:
    float cellSize;
    std::unordered_map<size_t, std::vector<int>> grid;

    size_t computeHash(int x, int y, int z) const {
        const size_t p1 = 73856093;
        const size_t p2 = 19349663;
        const size_t p3 = 83492791;
        return (static_cast<size_t>(x) * p1) ^ 
               (static_cast<size_t>(y) * p2) ^ 
               (static_cast<size_t>(z) * p3);
    }

    glm::ivec3 getCellCoords(const glm::vec3& point) const {
        return glm::ivec3(
            static_cast<int>(std::floor(point.x / cellSize)),
            static_cast<int>(std::floor(point.y / cellSize)),
            static_cast<int>(std::floor(point.z / cellSize))
        );
    }

public:
    explicit SpatialHash(float size = 2.0f) : cellSize(size) {}

    void clear() {
        grid.clear();
    }

    void insert(int bodyIndex, const AABB& bounds) {
        glm::ivec3 minCell = getCellCoords(bounds.minPt);
        glm::ivec3 maxCell = getCellCoords(bounds.maxPt);

        for (int x = minCell.x; x <= maxCell.x; ++x) {
            for (int y = minCell.y; y <= maxCell.y; ++y) {
                for (int z = minCell.z; z <= maxCell.z; ++z) {
                    size_t hashKey = computeHash(x, y, z);
                    grid[hashKey].push_back(bodyIndex);
                }
            }
        }
    }

    std::vector<std::pair<int, int>> getPotentialPairs() const {
        std::vector<std::pair<int, int>> pairs;

        for (const auto& [hash, bucket] : grid) {
            size_t count = bucket.size();
            if (count < 2) continue;

            for (size_t i = 0; i < count; ++i) {
                for (size_t j = i + 1; j < count; ++j) {
                    int idA = bucket[i];
                    int idB = bucket[j];

                    if (idA > idB) std::swap(idA, idB);
                    pairs.emplace_back(idA, idB);
                }
            }
        }

        std::sort(pairs.begin(), pairs.end());
        pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());

        return pairs;
    }
};