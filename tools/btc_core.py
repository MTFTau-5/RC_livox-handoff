"""Build only the upstream BTC descriptor pipeline. Keep the vendored files byte-exact."""
import hashlib
from pathlib import Path
import sys

src, dst = map(Path, sys.argv[1:])
dst.mkdir(parents=True, exist_ok=True)


def pinned(path, expected):
    text = (src / path).read_text()
    if hashlib.sha256(text.encode()).hexdigest() != expected:
        raise ValueError(f'Review the BTC adapter before changing pinned {path}')
    return text


def section(text, start, stop):
    i = text.index(start)
    return text[i:text.index(stop, i)]


h = pinned('include/btc.h', '766811d18d75a078d966a7cf8a3b4ca114ec3cd90b655061e5cc548047b2dfad')
cpp = pinned('src/btc.cpp', 'b14a7ac2e0320d41cae7c8fe852f95892d1154265cb72e2aa71f08194d50a24b')
# No ROS1 publishers, OpenCV config reader, internal loop database or Ceres ICP.
header = '''#pragma once
#include <pcl/common/io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Dense>
#include <execution>
#include <functional>
#include <unordered_map>
''' + section(h, '#define HASH_P', 'void down_sampling_voxel') + \
    section(h, 'double binary_similarity', 'void publish_std') + \
    section(h, 'class BtcDescManager', '  // search result') + '''
  std::function<void(std::vector<BinaryDescriptor>&)> select_corners;
  // The adapter supplies a gravity-leveled cloud. Reuse the native projection
  // and 50-bin descriptor on the horizontal plane through the sensor.
  void gravity_corners(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud,
                       std::vector<BinaryDescriptor> &out) {
    extract_binary(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(), cloud, out);
  }
''' + section(h, ' private:', '  // Select a specified') + '};\n'
header = header.replace('int64 operator()', 'int64_t operator()')
body = '#include "btc_core.h"\n' + section(cpp, 'double binary_similarity', 'void publish_binary') + \
    section(cpp, 'void BtcDescManager::GenerateBtcDescs', 'void BtcDescManager::SearchLoop') + \
    section(cpp, 'void BtcDescManager::init_voxel_map', 'void BtcDescManager::candidate_selector')
# Hook the optional ROI budget between native NMS and native triangle construction.
body = body.replace('history_binary_list_.push_back(binary_list);', '''if (select_corners) select_corners(binary_list);
  history_binary_list_.push_back(binary_list);''')
# Upstream assumes a non-empty plane list, enough neighbours, and a half-open height range.
body = body.replace('  int current_id = 1;', '  if (origin_list.empty()) return;\n  int current_id = 1;')
body = body.replace('  non_maxi_suppression(temp_binary_list);', '''  if (temp_binary_list.empty()) return;
  non_maxi_suppression(temp_binary_list);''')
body = body.replace('  double scale = 1.0 / config_setting_.std_side_resolution_;', '''  if (binary_list.size() < 3) return;
  double scale = 1.0 / config_setting_.std_side_resolution_;''')
body = body.replace('int K = config_setting_.descriptor_near_num_;',
                    'int K = std::min<int>(binary_list.size(), config_setting_.descriptor_near_num_);')
body = body.replace('int cut_num = (dis_threshold_max - dis_threshold_min) / high_inc;',
                    'int cut_num = std::lround((dis_threshold_max - dis_threshold_min) / high_inc);')
body = body.replace('cnt_list[cnt_index]++;', 'cnt_list[std::clamp(cnt_index, 0, cut_num-1)]++;')
body = body.replace('Eigen::Vector3d normal_1, normal_2, normal_3;',
                    'Eigen::Vector3d normal_1 = Eigen::Vector3d::Zero(), normal_2 = normal_1, normal_3 = normal_1;')
body = body.replace('std::cout << "[Description] reference plane normal:',
                    'if (print_debug_info_) std::cout << "[Description] reference plane normal:')
(dst / 'btc_core.h').write_text(header)
(dst / 'btc_core.cpp').write_text(body)
