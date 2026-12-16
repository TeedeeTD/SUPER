#include "marsim_render/marsim_render.hpp"
#include <limits>
#include <algorithm>

namespace marsim {

    MarsimRender::MarsimRender(const std::string& cfg_path_) {
        cfg_ = Config(cfg_path_);
        // Recompute cover_dis after downsample_res is loaded from YAML
        cfg_.cover_dis = 0.55f * 1.7321f * cfg_.downsample_res;
        cfg_.effect_range = cfg_.cover_dis / std::sin(0.5f * cfg_.polar_resolution * static_cast<float>(M_PI) / 180.0f);

        uniform_01 = std::uniform_real_distribution<decimal_t>(0.0f, 1.0f);
        eng = std::default_random_engine(419);

        if (!cfg_.pcd_name.empty()) {
            int status = pcl::io::loadPCDFile<PointType>(cfg_.pcd_name, cloud_color_mesh);
            if (status == -1) {
                std::cerr << " [MarsimRenderCPU] Failed to load PCD file: " << cfg_.pcd_name << std::endl;
            } else {
                pcl::PointCloud<PointType> clean_cloud;
                clean_cloud.points.reserve(cloud_color_mesh.points.size());
                map_points_.reserve(cloud_color_mesh.points.size());
                for (const auto& pt : cloud_color_mesh.points) {
                    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
                        clean_cloud.points.push_back(pt);
                        map_points_.emplace_back(pt.x, pt.y, pt.z);
                    }
                }
                clean_cloud.width = static_cast<uint32_t>(clean_cloud.points.size());
                clean_cloud.height = 1;
                clean_cloud.is_dense = true;
                cloud_color_mesh = std::move(clean_cloud);
                std::cout << " [MarsimRenderCPU] Loaded " << map_points_.size()
                          << " valid points from " << cfg_.pcd_name << std::endl;
            }
        }

        pattern_matrix = Eigen::MatrixXi::Zero(cfg_.width, cfg_.height);
        if (cfg_.lidar_type == UNDEFINED) {
            pattern_matrix.setConstant(1);
        }
        depth_buffer_.assign(static_cast<size_t>(cfg_.width) * cfg_.height, std::numeric_limits<float>::infinity());
    }

    void MarsimRender::renderOnceInWorld(const Eigen::Vector3f& camera_pos,
                                         const Eigen::Quaternionf& camera_q,
                                         const decimal_t& t_pattern_start,
                                         pcl::PointCloud<PointType>::Ptr output_pointcloud) {
        const int W = cfg_.width;
        const int H = cfg_.height;
        const float u0 = W * 0.5f;
        const float v0 = H * 0.5f;
        const float polar_res_rad = cfg_.polar_resolution / 180.0f * static_cast<float>(M_PI);
        const float inv_polar_res_rad = 1.0f / polar_res_rad;
        const float half_yaw_fov = (cfg_.is_360lidar ? 360.0f : cfg_.yaw_fov) * 0.5f / 180.0f * static_cast<float>(M_PI);
        const float half_vert_fov = cfg_.vertical_fov * 0.5f / 180.0f * static_cast<float>(M_PI);
        const float min_r = cfg_.sensing_blind;
        const float max_r = cfg_.sensing_horizon;
        const float min_r2 = min_r * min_r;
        const float max_r2 = max_r * max_r;

        // 1. Fill LiDAR ray scan pattern (matches original marsim_render.cpp)
        if (cfg_.lidar_type == AVIA) {
            pattern_matrix.setConstant(0);
            decimal_t w1 = 763.82589f;
            decimal_t w2 = -488.41293788f;
            decimal_t point_duration = 0.000004167f * 6.0f;
            decimal_t t_duration = 1.0f / static_cast<decimal_t>(cfg_.sensing_rate);
            decimal_t scale_x = 0.48f * W / 2.0f;
            decimal_t scale_y = 0.43f * H / 2.0f;
            int linestep = static_cast<int>(std::ceil(1.4 / 0.2));
            for (decimal_t t_i = t_pattern_start; t_i < t_pattern_start + t_duration; t_i += point_duration) {
                int x = static_cast<int>(std::round(scale_x * (std::cos(w1 * t_i) + std::cos(w2 * t_i))) + std::round(0.5 * W));
                int y = static_cast<int>(std::round(scale_y * (std::sin(w1 * t_i) + std::sin(w2 * t_i))) + std::round(0.5 * H));
                x = CLAMP(x, 0, W - 1);
                for (int k = -2; k <= 3; ++k) {
                    int yk = CLAMP(y + k * linestep, 0, H - 1);
                    pattern_matrix(x, yk) = 2;
                }
            }
        } else if (cfg_.lidar_type == GENERAL_360) {
            pattern_matrix.setConstant(0);
            double step = static_cast<double>(H) / 128.0;
            double random_offset = step * uniform_01(eng);
            for (int i = 0; i < 128; i++) {
                int y = static_cast<int>(std::round(i * step + random_offset));
                y = CLAMP(y, 0, H - 1);
                for (int j = 0; j < W; j++) {
                    pattern_matrix(j, y) = 2;
                }
            }
        } else if (cfg_.lidar_type == MID_360) {
            pattern_matrix.setConstant(0);
            double point_duration = 1.0 / 200000.0;
            double t_duration = 1.0 / static_cast<double>(cfg_.sensing_rate);
            double PI = 3.141519265357;
            for (double t_i = t_pattern_start; t_i < t_pattern_start + t_duration; t_i += point_duration) {
                int x = static_cast<int>((static_cast<int>(-std::round(-62050.63 * t_i + 3.11 * std::cos(314159.2 * t_i) * std::sin(628.318 * 2 * t_i))) % 360) / cfg_.polar_resolution);
                int y = static_cast<int>(std::round(25.5 * std::cos(20 * PI * t_i) + 4 * std::cos(2 * PI / 0.006 * t_i) * std::cos(10000 * PI * t_i) + 22.5) / cfg_.polar_resolution + std::round(0.5 * H));
                x = CLAMP(x, 0, W - 1);
                y = CLAMP(y, 0, H - 1);
                pattern_matrix(x, y) = 2;
            }
        }

        // 2. Equirectangular spherical Z-buffer rasterization (matches 360camera.vs + read_depth)
        std::fill(depth_buffer_.begin(), depth_buffer_.end(), std::numeric_limits<float>::infinity());

        const Eigen::Matrix3f body2world = camera_q.toRotationMatrix();
        const Eigen::Matrix3f world2body = body2world.transpose();

        // Camera frame matches glm::lookAt(pos, pos + body_x, body_z):
        // cam_x = -body_y, cam_y = body_z, cam_z = -body_x -> camera2world = [ -body_y, body_z, -body_x ]
        Eigen::Matrix3f camera2world;
        camera2world.col(0) = -body2world.col(1);
        camera2world.col(1) =  body2world.col(2);
        camera2world.col(2) = -body2world.col(0);

        const float cx = camera_pos.x();
        const float cy = camera_pos.y();
        const float cz = camera_pos.z();
        const float cover_dis = cfg_.cover_dis;

        const size_t N = map_points_.size();
        for (size_t i = 0; i < N; ++i) {
            const Eigen::Vector3f& p = map_points_[i];
            const float dx = p.x() - cx;
            const float dy = p.y() - cy;
            const float dz = p.z() - cz;
            const float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < min_r2 || d2 > max_r2) continue;

            const Eigen::Vector3f bp = world2body * Eigen::Vector3f(dx, dy, dz);
            const float depth = std::sqrt(d2);
            const float horiz = std::hypot(bp.x(), bp.y());
            const float az = std::atan2(bp.y(), bp.x());
            const float el = std::atan2(bp.z(), horiz);

            if (std::abs(az) > half_yaw_fov || std::abs(el) > half_vert_fov) continue;

            const int u_c = static_cast<int>(std::round(u0 - az * inv_polar_res_rad));
            const int v_c = static_cast<int>(std::round(v0 - el * inv_polar_res_rad));

            int half_px = 0;
            if (depth > cover_dis) {
                half_px = static_cast<int>(std::ceil(std::asin(cover_dis / depth) * inv_polar_res_rad));
            } else {
                half_px = static_cast<int>(std::ceil(0.5f * static_cast<float>(M_PI) * inv_polar_res_rad));
            }
            half_px = std::min(half_px, 16);

            const int v_min = std::max(0, v_c - half_px);
            const int v_max = std::min(H - 1, v_c + half_px);
            const int u_min = u_c - half_px;
            const int u_max = u_c + half_px;

            for (int v = v_min; v <= v_max; ++v) {
                float* row = &depth_buffer_[static_cast<size_t>(v) * W];
                for (int u_raw = u_min; u_raw <= u_max; ++u_raw) {
                    int u = u_raw;
                    if (cfg_.is_360lidar) {
                        u = ((u % W) + W) % W;
                    } else if (u < 0 || u >= W) {
                        continue;
                    }
                    if (depth < row[u]) {
                        row[u] = depth;
                    }
                }
            }
        }

        // 3. Back-project pattern hits into world point cloud (matches depth_to_pointcloud)
        output_pointcloud->points.clear();
        output_pointcloud->points.reserve(W * 128);
        for (int v = 0; v < H; ++v) {
            const float el_term = polar_res_rad * (static_cast<float>(v) - v0);
            const float cos_el = std::cos(el_term);
            const float sin_el = std::sin(el_term);
            const int pattern_row = H - 1 - v;
            const float* row = &depth_buffer_[static_cast<size_t>(v) * W];
            for (int u = 0; u < W; ++u) {
                if (pattern_matrix(u, pattern_row) <= 0) continue;
                const float depth = row[u];
                if (depth > cfg_.sensing_blind && depth < (cfg_.sensing_horizon - 0.1f)) {
                    const float az_term = polar_res_rad * (static_cast<float>(u) - u0);
                    Eigen::Vector3f temp_point(
                        depth * cos_el * std::sin(az_term),
                        -depth * sin_el,
                        -depth * cos_el * std::cos(az_term)
                    );
                    Eigen::Vector3f world_pt = camera2world * temp_point + camera_pos;
                    PointType pt;
                    pt.x = world_pt.x();
                    pt.y = world_pt.y();
                    pt.z = world_pt.z();
                    pt.intensity = 1.0f;
                    output_pointcloud->points.push_back(pt);
                }
            }
        }
        output_pointcloud->width = static_cast<uint32_t>(output_pointcloud->points.size());
        output_pointcloud->height = 1;
        output_pointcloud->is_dense = true;
    }

    void MarsimRender::renderOnceInBody(const Eigen::Vector3f& camera_pos,
                                        const Eigen::Quaternionf& camera_q,
                                        const decimal_t& t_pattern_start,
                                        pcl::PointCloud<PointType>::Ptr point_in_sensor) {
        pcl::PointCloud<PointType>::Ptr local_map(new pcl::PointCloud<PointType>);
        renderOnceInWorld(camera_pos, camera_q, t_pattern_start, local_map);
        Mat3f rot(camera_q);
        Eigen::Matrix4f sensor2world;
        sensor2world << rot(0,0), rot(0,1), rot(0,2), camera_pos.x(),
                        rot(1,0), rot(1,1), rot(1,2), camera_pos.y(),
                        rot(2,0), rot(2,1), rot(2,2), camera_pos.z(),
                        0, 0, 0, 1;
        Eigen::Matrix4f world2sensor = sensor2world.inverse();
        point_in_sensor->points.clear();
        pcl::transformPointCloud(*local_map, *point_in_sensor, world2sensor);
    }
}
