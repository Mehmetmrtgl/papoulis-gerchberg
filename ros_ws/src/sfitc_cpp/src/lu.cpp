#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <Eigen/Dense>

#include <vector>
#include <cstring>
#include <cmath>
#include <string>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using nav_msgs::msg::Odometry;

static inline double stamp_to_sec(const builtin_interfaces::msg::Time &t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

static inline int find_offset(const std::vector<PointField> &fields, const std::string &name) {
  for (const auto &f : fields) {
    if (f.name == name) return static_cast<int>(f.offset);
  }
  return -1;
}

static inline std::vector<PointField> make_xyz_fields() {
  std::vector<PointField> f(3);
  f[0].name = "x"; f[0].offset = 0;  f[0].datatype = PointField::FLOAT32; f[0].count = 1;
  f[1].name = "y"; f[1].offset = 4;  f[1].datatype = PointField::FLOAT32; f[1].count = 1;
  f[2].name = "z"; f[2].offset = 8;  f[2].datatype = PointField::FLOAT32; f[2].count = 1;
  return f;
}

class PcTransformer : public rclcpp::Node {
public:
  PcTransformer() : Node("point_cloud_transformer_cpp") {
    pc_history_size_ = this->declare_parameter<int>("pc_history_size", 10);
    pc_topic_        = this->declare_parameter<std::string>("pc_topic", "/velodyne_points");
    odom_topic_      = this->declare_parameter<std::string>("odom_topic", "/odom");

    publish_transformed_ = this->declare_parameter<bool>("publish_transformed", true);
    publish_cumulative_  = this->declare_parameter<bool>("publish_cumulative", true);
    publish_cum_origin_  = this->declare_parameter<bool>("publish_cumulative_origin", true);

    transformed_topic_   = this->declare_parameter<std::string>("point_cloud_transformed", "/transformed_point_cloud");
    cumulative_topic_    = this->declare_parameter<std::string>("point_cloud_cumulative", "/cumulative_point_cloud");
    cum_origin_topic_    = this->declare_parameter<std::string>("point_cloud_cumulative_origin", "/cumulative_origin_point_cloud");

    // Approx sync
    sync_queue_size_ = this->declare_parameter<int>("sync_queue_size", 10);
    slop_sec_        = this->declare_parameter<double>("slop_sec", 0.1);

    // [lu-nokta-siniri] Tarama başına tampon boyu P. 0: ilk taramanın nokta sayısı (önceki davranış; daha büyük
    // taramaların fazlası, yani taramanın son dilimi atılır: bilinen sorun 5). > 0: P bu değer (ilk tarama daha büyükse
    // o). VLP-16'nın bir turu en çok 16 x 1800 = 28 800 nokta; 32000 ile hiçbir nokta atılmaz.
    max_points_param_ = this->declare_parameter<int>("max_points_per_scan", 0);

    // [lu-lidar-ofset] LiDAR'ın base_link'e göre konumu b (m). Odometri base_link'in pozunu verir; tarama önce b kadar
    // kaydırılıp base_link'e getirilir, taşındıktan sonra geri alınır. LiDAR'ın base_link'e göre dönüklüğü yok sayılır
    // (CitrusFarm'da birim). Üçü de 0: b yok sayılır (önceki davranış, çıktı bit bit aynı).
    lidar_offset_ = Eigen::Vector3f(
      static_cast<float>(this->declare_parameter<double>("lidar_offset_x", 0.0)),
      static_cast<float>(this->declare_parameter<double>("lidar_offset_y", 0.0)),
      static_cast<float>(this->declare_parameter<double>("lidar_offset_z", 0.0)));
    use_offset_ = lidar_offset_.squaredNorm() > 0.0f;

    // QoS knobs
    std::string pub_reliability = this->declare_parameter<std::string>("pub_reliability", "best_effort"); // "best_effort" or "reliable"

    // Subs QoS (typical)
    auto pc_qos   = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();

    // Pub QoS
    rclcpp::QoS out_qos(rclcpp::KeepLast(1));
    if (pub_reliability == "reliable") out_qos.reliable();
    else out_qos.best_effort();

    if (publish_transformed_) {
      pub_transformed_ = this->create_publisher<PointCloud2>(transformed_topic_, out_qos);
    }
    if (publish_cumulative_) {
      pub_cumulative_ = this->create_publisher<PointCloud2>(cumulative_topic_, out_qos);
    }
    if (publish_cum_origin_) {
      pub_cum_origin_ = this->create_publisher<PointCloud2>(cum_origin_topic_, out_qos);
    }

    // message_filters subscribers
    pc_sub_.subscribe(this, pc_topic_, pc_qos.get_rmw_qos_profile());
    odom_sub_.subscribe(this, odom_topic_, odom_qos.get_rmw_qos_profile());

    using Policy = message_filters::sync_policies::ApproximateTime<PointCloud2, Odometry>;
    sync_.reset(new message_filters::Synchronizer<Policy>(Policy(sync_queue_size_), pc_sub_, odom_sub_));
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop_sec_));
    sync_->registerCallback(std::bind(&PcTransformer::cb, this, std::placeholders::_1, std::placeholders::_2));

    xyz_fields_ = make_xyz_fields();

    RCLCPP_INFO(get_logger(),
      "Started. pc_history_size=%d pc_topic=%s odom_topic=%s pub_reliability=%s",
      pc_history_size_, pc_topic_.c_str(), odom_topic_.c_str(), pub_reliability.c_str()
    );
    RCLCPP_INFO(get_logger(), "lidar_offset (base_link -> LiDAR) = %.4f %.4f %.4f m (%s)",
      lidar_offset_.x(), lidar_offset_.y(), lidar_offset_.z(), use_offset_ ? "kullanılıyor" : "yok sayılıyor");
    RCLCPP_INFO(get_logger(), "max_points_per_scan = %d (%s)", max_points_param_,
      max_points_param_ > 0 ? "tampon bu boyda" : "0: ilk taramanın boyu, önceki davranış");
  }

private:
  // Params
  int pc_history_size_{10};
  std::string pc_topic_, odom_topic_;
  bool publish_transformed_{true};
  bool publish_cumulative_{true};
  bool publish_cum_origin_{true};
  std::string transformed_topic_, cumulative_topic_, cum_origin_topic_;
  int sync_queue_size_{10};
  double slop_sec_{0.1};
  Eigen::Vector3f lidar_offset_{Eigen::Vector3f::Zero()};
  bool use_offset_{false};
  int max_points_param_{0};                 // [lu-nokta-siniri] 0: P ilk taramanın boyu
  size_t stat_scans_{0}, stat_in_{0}, stat_dropped_{0};

  // Publishers
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_transformed_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_cumulative_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_cum_origin_;

  // message_filters
  message_filters::Subscriber<PointCloud2> pc_sub_;
  message_filters::Subscriber<Odometry> odom_sub_;
  std::shared_ptr<message_filters::Synchronizer<
    message_filters::sync_policies::ApproximateTime<PointCloud2, Odometry>
  >> sync_;

  // Output fields (XYZ only)
  std::vector<PointField> xyz_fields_;

  // Preallocated buffers
  bool buffers_ready_{false};
  size_t max_points_per_scan_{0};   // determined from first cloud size
  size_t ring_idx_{0};              // where to write next scan (0..H-1)

  std::vector<float> ring_transformed_; // size = H * P * 3  (dünya çerçevesinde: R_i x + p_i)
  std::vector<uint32_t> ring_counts_;   // valid points per scan

  std::vector<float> out_cumulative_;   // size = H * P * 3
  std::vector<float> out_cum_origin_;   // size = H * P * 3

  void init_buffers(size_t points_per_scan) {
    max_points_per_scan_ = (max_points_param_ > 0)
        ? std::max(points_per_scan, static_cast<size_t>(max_points_param_)) : points_per_scan;
    const size_t H = static_cast<size_t>(pc_history_size_);
    const size_t P = max_points_per_scan_;

    ring_transformed_.assign(H * P * 3, 0.0f);
    ring_counts_.assign(H, 0);

    out_cumulative_.assign(H * P * 3, 0.0f);
    out_cum_origin_.assign(H * P * 3, 0.0f);

    buffers_ready_ = true;

    RCLCPP_INFO(get_logger(), "Buffers initialized: H=%zu P=%zu (max points/scan)", H, P);
  }

  static inline void prepare_cloud_xyz(PointCloud2 &msg,
                                       const std::vector<PointField> &fields_xyz,
                                       const std::string &frame_id,
                                       const builtin_interfaces::msg::Time &stamp,
                                       size_t point_count) {
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(point_count);
    msg.fields = fields_xyz;
    msg.is_bigendian = false;
    msg.point_step = 12; // XYZ float32
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = true;
    msg.data.resize(point_count * 12);
  }

  static inline void copy_xyz_to_msg(PointCloud2 &msg, const float *src_xyz, size_t point_count) {
    std::memcpy(msg.data.data(), src_xyz, point_count * 12);
  }

  void cb(const PointCloud2::ConstSharedPtr pc,
          const Odometry::ConstSharedPtr odom) {

    const double pc_time = stamp_to_sec(pc->header.stamp);
    (void)pc_time; // keep if you want to log

    const size_t n_in = static_cast<size_t>(pc->width) * static_cast<size_t>(pc->height);
    if (!buffers_ready_) init_buffers(n_in);

    // Require x/y/z offsets
    const int ox = find_offset(pc->fields, "x");
    const int oy = find_offset(pc->fields, "y");
    const int oz = find_offset(pc->fields, "z");
    if (ox < 0 || oy < 0 || oz < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Input cloud missing x/y/z fields.");
      return;
    }

    // Pose
    Eigen::Vector3f t(odom->pose.pose.position.x,
                      odom->pose.pose.position.y,
                      odom->pose.pose.position.z);

    Eigen::Quaternionf q(
      odom->pose.pose.orientation.w,
      odom->pose.pose.orientation.x,
      odom->pose.pose.orientation.y,
      odom->pose.pose.orientation.z
    );
    q.normalize();
    const Eigen::Matrix3f R = q.toRotationMatrix();

    // Where to write in ring
    const size_t P = max_points_per_scan_;
    const size_t base = ring_idx_ * P * 3;

    float *dstT = ring_transformed_.data() + base;

    const uint8_t *data = pc->data.data();
    size_t count = 0;

    // Extract -> transform -> store
    // NOTE: only uses x/y/z like your Python
    for (size_t i = 0; i < n_in && i < P; ++i) {
      const uint8_t *p = data + i * pc->point_step;

      float x = *reinterpret_cast<const float*>(p + ox);
      float y = *reinterpret_cast<const float*>(p + oy);
      float z = *reinterpret_cast<const float*>(p + oz);

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

      // Dünyada: y = R_i (x + b) + p_i  (b = 0 iken R_i x + p_i)
      Eigen::Vector3f v = use_offset_ ? Eigen::Vector3f(R * (Eigen::Vector3f(x, y, z) + lidar_offset_) + t)
                                      : Eigen::Vector3f(R * Eigen::Vector3f(x, y, z) + t);
      dstT[count*3 + 0] = v.x();
      dstT[count*3 + 1] = v.y();
      dstT[count*3 + 2] = v.z();

      ++count;
    }

    ring_counts_[ring_idx_] = static_cast<uint32_t>(count);

    // [lu-nokta-siniri] P'yi aşan noktalar (taramanın sonu) okunmuyor; payı 100 taramada bir yazılır.
    stat_scans_ += 1;
    stat_in_ += n_in;
    stat_dropped_ += (n_in > P) ? (n_in - P) : 0;
    if (stat_scans_ % 100 == 0) {
      RCLCPP_INFO(get_logger(), "Son 100 taramada P'yi (%zu) aşan, atılan nokta payı: %%%.2f", P,
                  100.0 * static_cast<double>(stat_dropped_) / static_cast<double>(std::max<size_t>(stat_in_, 1)));
      stat_in_ = 0;
      stat_dropped_ = 0;
    }
    ring_idx_ = (ring_idx_ + 1) % static_cast<size_t>(pc_history_size_);

    // Publish transformed (this scan)
    if (publish_transformed_ && pub_transformed_) {
      PointCloud2 out;
      prepare_cloud_xyz(out, xyz_fields_, pc->header.frame_id, pc->header.stamp, count);
      copy_xyz_to_msg(out, dstT, count);
      pub_transformed_->publish(out);
    }

    // Build cumulative (H scans) into contiguous output buffers (no allocs)
    size_t total = 0;
    size_t write = 0;

    // Hareket telafisi: penceredeki her tarama en yeni taramanın (bu taramanın) çerçevesine taşınır.
    // i. tarama dünyada y = R_i x + p_i olarak saklı (ring_transformed_). En yeni taramanın pozu (R_n, p_n)
    // ile:  z = R_n^T (y - p_n) = R_n^T (R_i x + p_i - p_n).
    // En yeni taramanın kendisi için z = x (ham tarama); eskiler robotun o andan beri yaptığı hareket kadar
    // geri kaydırılır. (Önceki hâli z = R_i x idi: konum hiç kullanılmıyor, yön mutlak olarak uygulanıyordu.)
    // lidar_offset (b) verilmişse: z = R_n^T (R_i (x + b) + p_i - p_n) - b. Verilmemişse b yok sayılır;
    // hatası |(R_n^T R_i - I) b| ~ |b_xy|·(pencere içindeki dönüş açısı).
    const Eigen::Matrix3f Rn_T = R.transpose();

    // We publish in chronological ring order: oldest -> newest
    for (int k = 0; k < pc_history_size_; ++k) {
      const size_t idx = (ring_idx_ + static_cast<size_t>(k)) % static_cast<size_t>(pc_history_size_);
      const uint32_t c = ring_counts_[idx];
      const float *srcT = ring_transformed_.data() + idx * P * 3;

      if (c == 0) continue;

      std::memcpy(out_cumulative_.data() + write*3, srcT, static_cast<size_t>(c) * 12);
      float *dstZ = out_cum_origin_.data() + write*3;
      for (uint32_t j = 0; j < c; ++j) {
        const Eigen::Vector3f y(srcT[j*3 + 0], srcT[j*3 + 1], srcT[j*3 + 2]);
        Eigen::Vector3f zv = Rn_T * (y - t);
        if (use_offset_) zv -= lidar_offset_;
        dstZ[j*3 + 0] = zv.x();
        dstZ[j*3 + 1] = zv.y();
        dstZ[j*3 + 2] = zv.z();
      }

      write += c;
      total += c;
    }

    // Publish cumulative (all frames)
    if (publish_cumulative_ && pub_cumulative_) {
      PointCloud2 cum;
      prepare_cloud_xyz(cum, xyz_fields_, pc->header.frame_id, pc->header.stamp, total);
      copy_xyz_to_msg(cum, out_cumulative_.data(), total);
      pub_cumulative_->publish(cum);
    }

    // Publish cumulative origin (all frames)
    if (publish_cum_origin_ && pub_cum_origin_) {
      PointCloud2 cumO;
      prepare_cloud_xyz(cumO, xyz_fields_, pc->header.frame_id, pc->header.stamp, total);
      copy_xyz_to_msg(cumO, out_cum_origin_.data(), total);
      pub_cum_origin_->publish(cumO);
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PcTransformer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
