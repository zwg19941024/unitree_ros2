#include "ray_caster.h"
#include "grid_map.h"

namespace ground_robot_planner
{

// 初始化射线
void RayCaster::setInput(const Eigen::Vector3d &origin, const Eigen::Vector3d &end,
                         double resolution, const Eigen::Vector3i &grid_size, GridMap *map)
{
  origin_ = origin;
  end_ = end;
  dir_ = (end - origin).normalized();
  resolution_ = resolution;
  grid_size_ = grid_size;
  map_ = map;
  total_distance_ = (end - origin).norm();

  // 计算方向的倒数(避免除零)
  inv_dir_ = Eigen::Vector3d(
      std::abs(dir_.x()) < 1e-6 ? 1e10 : 1.0 / dir_.x(),
      std::abs(dir_.y()) < 1e-6 ? 1e10 : 1.0 / dir_.y(),
      std::abs(dir_.z()) < 1e-6 ? 1e10 : 1.0 / dir_.z());

  // 确定步进方向
  step_x_ = dir_.x() > 0 ? 1 : -1;
  step_y_ = dir_.y() > 0 ? 1 : -1;
  step_z_ = dir_.z() > 0 ? 1 : -1;

  // 计算起点和终点索引
  current_idx_ = map_->posToIndex(origin);
  end_idx_ = map_->posToIndex(end);

  // 计算下一个边界的位置
  Eigen::Vector3i next_idx = current_idx_ + Eigen::Vector3i(step_x_, step_y_, step_z_);
  Eigen::Vector3d next_pos = map->indexToPos(next_idx);
  double next_x = next_pos.x();
  double next_y = next_pos.y();
  double next_z = next_pos.z();

  // 计算到下一个边界的时间
  t_max_x_ = (next_x - origin_.x()) * inv_dir_.x();
  t_max_y_ = (next_y - origin_.y()) * inv_dir_.y();
  t_max_z_ = (next_z - origin_.z()) * inv_dir_.z();

  // 如果方向是负的，调整t_max
  if (dir_.x() < 0)
    t_max_x_ = -t_max_x_;
  if (dir_.y() < 0)
    t_max_y_ = -t_max_y_;
  if (dir_.z() < 0)
    t_max_z_ = -t_max_z_;

  // 计算穿过一个格子所需的时间
  t_delta_x_ = resolution_ * std::abs(inv_dir_.x());
  t_delta_y_ = resolution_ * std::abs(inv_dir_.y());
  t_delta_z_ = resolution_ * std::abs(inv_dir_.z());
}

// 执行一步射线追踪，返回当前索引
bool RayCaster::step(Eigen::Vector3i &out_idx)
{
  // 返回当前索引
  out_idx = current_idx_;

  // 检查是否到达终点
  if (current_idx_ == end_idx_) {
    return false;
  }

  // 计算当前位置到起点的距离
  Eigen::Vector3d current_pos = map_->indexToPos(current_idx_);
  double current_distance = (current_pos - origin_).norm();
  
  // 如果超过总距离，停止追踪
  if (current_distance > total_distance_) {
    return false;
  }

  // 确定下一步方向（选择t_max最小的方向）
  if (t_max_x_ < t_max_y_ && t_max_x_ < t_max_z_)
  {
    current_idx_.x() += step_x_;
    t_max_x_ += t_delta_x_;
  }
  else if (t_max_y_ < t_max_z_)
  {
    current_idx_.y() += step_y_;
    t_max_y_ += t_delta_y_;
  }
  else
  {
    current_idx_.z() += step_z_;
    t_max_z_ += t_delta_z_;
  }

  // 检查新索引是否在地图内
  return map_->isInMap(current_idx_);
}

} // namespace ground_robot_planner