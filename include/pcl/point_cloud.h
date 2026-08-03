#ifndef AVOID_MPC_PCL_POINT_CLOUD_H
#define AVOID_MPC_PCL_POINT_CLOUD_H

#include <memory>
#include <utility>
#include <vector>

namespace pcl {

template <typename PointT> struct PointCloud {
    using Ptr = std::shared_ptr<PointCloud<PointT>>;

    std::vector<PointT> points;
    bool is_dense{true};

    bool empty() const {
        return points.empty();
    }

    std::size_t size() const {
        return points.size();
    }

    void push_back(const PointT &point) {
        points.push_back(point);
    }

    template <typename... Args> void emplace_back(Args &&...args) {
        points.emplace_back(std::forward<Args>(args)...);
    }

    PointT &operator[](std::size_t index) {
        return points[index];
    }

    const PointT &operator[](std::size_t index) const {
        return points[index];
    }

    typename std::vector<PointT>::iterator begin() {
        return points.begin();
    }

    typename std::vector<PointT>::iterator end() {
        return points.end();
    }

    typename std::vector<PointT>::const_iterator begin() const {
        return points.begin();
    }

    typename std::vector<PointT>::const_iterator end() const {
        return points.end();
    }
};

} // namespace pcl

#endif
