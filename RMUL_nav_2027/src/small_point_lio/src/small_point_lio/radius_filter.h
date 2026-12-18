#pragma once

#include "../common/common.h"
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace small_point_lio {

// 单帧自适应半径离群点过滤。所有查询使用同一份输入，删除点不会级联。
class RadiusFilter {
    struct Cell {
        int x, y, z;
        bool operator==(const Cell& b) const { return x == b.x && y == b.y && z == b.z; }
    };
    struct Hash {
        size_t operator()(Cell c) const {
            return (static_cast<unsigned>(c.x) * 73856093u) ^
                   (static_cast<unsigned>(c.y) * 19349663u) ^
                   (static_cast<unsigned>(c.z) * 83492791u);
        }
    };
    using Points = std::vector<common::Point>;
    std::unordered_map<Cell, size_t, Hash> heads;
    std::vector<size_t> next;
    std::vector<unsigned char> keep;
    const float base, gain, cap;
    const int minimum;

    Cell cell(const Eigen::Vector3f& p) const {
        return {int(std::floor(p.x()/cap)), int(std::floor(p.y()/cap)), int(std::floor(p.z()/cap))};
    }

    bool supported(const Points& points, size_t i) const {
        const auto& p = points[i].position;
        const auto c = cell(p);
        const float radius = std::min(cap, base + gain * p.norm());
        int count = 0;
        auto visit = [&](Cell key) {
            const auto it = heads.find(key);
            if (it == heads.end()) return false;
            for (size_t j = it->second; j < points.size(); j = next[j]) {
                if (j != i && (points[j].position - p).squaredNorm() <= radius*radius &&
                    ++count >= minimum) return true;
            }
            return false;
        };
        // 格宽等于最大半径，先查本格，最多再查 26 个相邻格。
        if (visit(c)) return true;
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
                for (int z = -1; z <= 1; ++z)
                    if ((x || y || z) && visit({c.x+x, c.y+y, c.z+z})) return true;
        return false;
    }

public:
    RadiusFilter(float base_m, float gain_m, float max_m, int neighbors)
        : base(base_m), gain(gain_m), cap(max_m), minimum(neighbors) {
        if (!(base >= .001f && base <= cap && cap <= 10.f && gain >= 0.f &&
              std::isfinite(gain) && minimum >= 1))
            throw std::invalid_argument("Invalid denoise radius, gain or neighbor count");
    }

    // 输入已通过有效性和测距范围检查。保持原始时间戳、点坐标和顺序。
    void apply(Points& points) {
        heads.clear();
        heads.reserve(points.size());
        next.resize(points.size());
        keep.resize(points.size());
        for (size_t i = 0; i < points.size(); ++i) {
            auto it = heads.try_emplace(cell(points[i].position), points.size()).first;
            next[i] = it->second;
            it->second = i;
        }
        for (size_t i = 0; i < points.size(); ++i) keep[i] = supported(points, i);
        size_t out = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            if (keep[i]) points[out++] = points[i];
        }
        points.resize(out);
    }
};

}  // namespace small_point_lio
