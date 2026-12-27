#pragma once

#include "Vec3.hpp"
#include <cmath>
#include <cstddef>
#include <functional>
#include <unordered_map>
#include <vector>

// Integer coordinates of a spatial grid cell.
struct Cell {
  int x;
  int y;
  int z;

  bool operator==(const Cell &other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

// Hash function for using cells as unordered_map keys.
struct CellHash {
  std::size_t operator()(const Cell &cell) const {
    std::size_t hx = static_cast<std::size_t>(cell.x) * 73856093ULL;

    std::size_t hy = static_cast<std::size_t>(cell.y) * 19349663ULL;

    std::size_t hz = static_cast<std::size_t>(cell.z) * 83492791ULL;

    return hx ^ hy ^ hz;
  }
};

class SpatialHash {
public:
  explicit SpatialHash(double cellSize) : cellSize(cellSize) {}

  // Convert a world position into integer grid coordinates.
  Cell getCell(const Vec3 &position) const {
    return {static_cast<int>(std::floor(position.x / cellSize)),
            static_cast<int>(std::floor(position.y / cellSize)),
            static_cast<int>(std::floor(position.z / cellSize))};
  }
  // Insert a particle index into its corresponding grid cell.
  void insert(const Vec3 &position, std::size_t index) {
    Cell cell = getCell(position);
    cells[cell].push_back(index);
  }
  // Remove all stored cells and particle indices.
  void clear() { cells.clear(); }
  // Collect particle indices from the current cell
  // and its 26 neighboring cells.
  std::vector<std::size_t> query(const Vec3 &position) const {
    std::vector<std::size_t> neighbors;

    Cell center = getCell(position);

    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {

          // Calculate neighboring cell coordinates.
          Cell neighbor{center.x + dx, center.y + dy, center.z + dz};

          // Check whether the cell exists.
          auto it = cells.find(neighbor);

          if (it != cells.end()) {
            neighbors.insert(neighbors.end(), it->second.begin(),
                             it->second.end());
          }
        }
      }
    }

    return neighbors;
  }
  // Visit neighboring particle candidates without
  // allocating a temporary vector.
  template <typename Func>
  void forEachNeighbor(const Vec3 &position, Func &&func) const {
    Cell center = getCell(position);

    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {

          Cell neighbor{center.x + dx, center.y + dy, center.z + dz};

          auto it = cells.find(neighbor);

          if (it == cells.end())
            continue;

          // Process candidates directly.
          for (std::size_t index : it->second) {
            func(index);
          }
        }
      }
    }
  }

private:
  double cellSize;

  std::unordered_map<Cell, std::vector<std::size_t>, CellHash> cells;
};
