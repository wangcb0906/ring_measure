
#include <pcl/io/ply_io.h>
#include <pcl/common/centroid.h>
#include <pcl/search/kdtree.h>

#include <pcl/segmentation/extract_clusters.h>
#include <pcl/features/normal_3d.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/filters/passthrough.h>
#include <pcl/ml/kmeans.h>

#include <chrono>
#include <spdlog/spdlog.h>
#include <spdlog/fmt/std.h>
#include <fmt/ranges.h>
// k means algorithm
#include <opencv2/core.hpp>

#include "denoise.hpp"
#include "visualization.hpp"

namespace {
    namespace spdl=spdlog::level;
    struct RGBColor {
        uint8_t r, g, b;
    };
    // Classic Distinct Palette (Red, Green, Blue, Yellow)
    std::vector<RGBColor> cluster_colors = {
        {255, 0,   0},   // Cluster 0: Pure Red
        {0,   255, 0},   // Cluster 1: Pure Green
        {0,   0,   255}, // Cluster 2: Pure Blue
        {255, 255, 0}    // Cluster 3: Yellow
    };
    
    // The curvature in PCL is stored as float.
    float getCurvThld(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloud,
                      const std::filesystem::path ply_path,
                      const RingMeasure::RegionGrowing& params,
                      const int scans,
                      const std::shared_ptr<spdlog::logger> &logger)
    {

        /// Mode1 is driven by kmeans clustering.
        /// Mode2 is driven by the percentile setting, which depends on an extra parameter.
        /// Mode3 takes the smaller value from MODE1 and MODE2, which is more robust to noise
        /// at the risk of discarding some valid points.
        auto mode = params.curv_thld_mode;

        std::vector<std::vector<float>> points;
        points.reserve(cloud->size());
        for (const auto& pt : *cloud) {
            points.push_back({pt.curvature});
        }
        
        float kmeans_curv_thld;
        if(mode != RingMeasure::Modes::MODE2){
            pcl::Kmeans kmeans(cloud->size(), 1u);
            kmeans.setClusterSize(2);
            kmeans.setInputData(points);
            kmeans.kMeans();
            auto centroids = kmeans.get_centroids();
            std::vector<size_t> cluster_sizes(centroids.size(), 0);
            #if SPDLOG_LEVEL_TRACE >= ACTIVE_LOG_LEVEL
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
            #endif
            SPDLOG_EXEC(logger, spdl::trace, colored_cloud->resize(cloud->size()););
            for (size_t i = 0; i < cloud->size(); ++i) {
                const auto& pt = cloud->points[i];
                float curv = pt.curvature;
                int best_cluster = 0;
                float min_dist = std::numeric_limits<float>::max();
                for (size_t c = 0; c < centroids.size(); ++c) {
                    float dist = std::abs(curv - centroids[c][0]);
                    if (dist < min_dist) {
                        min_dist = dist;
                        best_cluster = static_cast<int>(c);
                    }
                }
                SPDLOG_EXEC(logger, spdl::trace,
                    auto& dest = colored_cloud->points[i];
                    dest.x = pt.x;
                    dest.y = pt.y;
                    dest.z = pt.z;
                    dest.r = cluster_colors[best_cluster].r;
                    dest.g = cluster_colors[best_cluster].g;
                    dest.b = cluster_colors[best_cluster].b;
                );
                cluster_sizes[best_cluster]++;
            }
            SPDLOG_LOGGER_TRACE(logger, "Cluster sizes: {}", fmt::join(cluster_sizes, ", "));
            SPDLOG_LOGGER_TRACE(logger, "Saving the visualized clustering of normal to {}.", ply_path);
            SPDLOG_EXEC(logger, spdl::trace, RingMeasure::savePLY(ply_path, *colored_cloud));
            kmeans_curv_thld = (centroids[0][0] + centroids[1][0]) / 2.0f;
            SPDLOG_LOGGER_TRACE(logger, "Curvature threshold determined by k-means: {}", kmeans_curv_thld);
        }

        float percentile_curv_thld;
        if(mode != RingMeasure::Modes::MODE1){
            std::sort(points.begin(), points.end(), 
                      [](const std::vector<float>& a, const std::vector<float>& b)
                      {
                        return a[0] > b[0]; // Greater than for descending order
                      }
            );
            float ratio = params.curv_thld_ratio;
            int percentile_index = scans * ratio;
            if (percentile_index >= points.size())
            {
                return -1.0f; 
                // This function does not work due to previous reconstruction or segmentation error.
                // The percentile index is out of bounds.
            }
            percentile_curv_thld = points[percentile_index][0];
            SPDLOG_LOGGER_TRACE(logger, "Percentile index for curvature threshold: {} and value: {}", percentile_index, percentile_curv_thld);
        }
        float curv_thld = 0.0f;
        switch(mode){
            case RingMeasure::Modes::MODE1:
                curv_thld = kmeans_curv_thld;
                break;
            case RingMeasure::Modes::MODE2:
                curv_thld = percentile_curv_thld;
                break;
            case RingMeasure::Modes::MODE3:
                curv_thld = std::min(kmeans_curv_thld, percentile_curv_thld);
                break;
            default:
                SPDLOG_LOGGER_ERROR(logger, "Unknown curvature threshold mode: {}", static_cast<int>(mode));
                throw std::runtime_error("Unknown curvature threshold mode");
        }

        SPDLOG_LOGGER_DEBUG(logger, "Final curvature threshold: {}", curv_thld);
        return curv_thld;
    }

    // The normal in PCL is stored as float.
    float getNormalThld(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloud,
                        const std::filesystem::path ply_path,
                        const std::shared_ptr<spdlog::logger> &logger)
    {

        pcl::Kmeans kmeans(cloud->size(), 1u);
        kmeans.setClusterSize(4);
        for (const auto& pt : *cloud) {
            std::vector<float> vec;
            vec.push_back(std::abs(pt.normal_y));
            kmeans.addDataPoint(vec);
        }
        kmeans.kMeans();
        auto centroids_ = kmeans.get_centroids();
        std::vector<float> centroids(centroids_.size());
        std::transform(centroids_.begin(), centroids_.end(), centroids.begin(), 
                      [](const std::vector<float>& row)
                      {
                           return row[0];
                      }
        );

        SPDLOG_LOGGER_DEBUG(logger, "K-means centroids for normal_y: {}", fmt::join(centroids, ", "));
        
        std::vector<size_t> cluster_sizes(centroids.size(), 0);
        auto colored_cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
        SPDLOG_EXEC(logger, spdl::trace, colored_cloud->resize(cloud->size()););
        for (size_t i = 0; i < cloud->size(); ++i) {
            const auto& pt = cloud->points[i];
            float normal_y = std::abs(pt.normal_y);
            int best_cluster = 0;
            float min_dist = std::numeric_limits<float>::max();
            for (size_t c = 0; c < centroids.size(); ++c) {
                // Calculate Euclidean distance to centroid c
                float dist = std::abs(normal_y - centroids[c]);
                if (dist < min_dist) {
                    min_dist = dist;
                    best_cluster = static_cast<int>(c);
                }
            }
            cluster_sizes[best_cluster]++;
            SPDLOG_EXEC(logger, spdl::trace,
                auto& dest = colored_cloud->points[i];
                dest.x = pt.x;
                dest.y = pt.y;
                dest.z = pt.z;
                dest.r = cluster_colors[best_cluster].r;
                dest.g = cluster_colors[best_cluster].g;
                dest.b = cluster_colors[best_cluster].b;
            );
        }
        SPDLOG_LOGGER_DEBUG(logger, "K-means cluster sizes: {}", fmt::join(cluster_sizes, ", "));
        centroids.erase(
            std::remove_if(centroids.begin(), centroids.end(), [](const float& val) {
                return std::isnan(val);
            }),
            centroids.end()
        );
        SPDLOG_LOGGER_TRACE(logger, "Before sorting: centroids = [{}]", fmt::join(centroids, ", "));
        // Sort the array in descending order becasue acos is a decreasing function.
        std::sort(centroids.begin(), centroids.end(), 
                 [](const float& a, const float& b)
                 {
                     return a > b;
                 }
        );
        SPDLOG_LOGGER_TRACE(logger, "After filtering and sorting: centroids = [{}]", fmt::join(centroids, ", "));
        std::for_each(centroids.begin(), centroids.end(), [](float& val) {
            val = std::acos(val);
        });
        SPDLOG_LOGGER_TRACE(logger, "Convert to radians: centroids = [{}]", fmt::join(centroids, ", "));
        std::vector<float> diffs(centroids.size());
        std::adjacent_difference(centroids.begin(), centroids.end(), diffs.begin());
        // skip the first element of diffs since it's not a valid difference
        // 2 points divided by 3
        // 3 points divded by 2
        // 4 points, keep the minimal
        float thld = *std::min_element(diffs.begin() + 1, diffs.end()) / (5 - diffs.size());
        SPDLOG_LOGGER_TRACE(logger, "Size of differences: {}", diffs.size());
        SPDLOG_LOGGER_TRACE(logger, "Differences between adjacent centroids: {}", fmt::join(diffs, ", "));
        SPDLOG_LOGGER_TRACE(logger, "Saving the visualized clustering of normal to {}.", ply_path);
        SPDLOG_EXEC(logger, spdl::trace, RingMeasure::savePLY(ply_path, *colored_cloud));
        // Take the average of the first two centroids as the normal threshold
        SPDLOG_LOGGER_DEBUG(logger, "Normal threshold determined by k-means: {} degrees", thld * 180.0f / M_PI);
        return thld;
    }
}

namespace RingMeasure {

    std::vector<pcl::PointIndices>
    ECSegStrategy::segment(
        std::shared_ptr<spdlog::logger> logger,
        const Euclidean &param,
        float cam_res,
        const pcl::PointCloud<pcl::PointXYZ>::Ptr &input)
    {
        // 1. Create a KdTree for fast spatial search
        auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        tree->setInputCloud(input);
      
        // 2. Vector to hold indices of each detected cluster
        std::vector<pcl::PointIndices> ec_out_indices;
      
        // 3. Configure EuclideanClusterExtractor
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(cam_res + param.ec_tol_offset);
        ec.setMinClusterSize(param.min_cluster_size);
        ec.setMaxClusterSize(input->size());
        ec.setSearchMethod(tree);
        ec.setInputCloud(input);
      
        // 4. Extract clusters
        {
            #if SPDLOG_LEVEL_DEBUG >= ACTIVE_LOG_LEVEL
                auto start_time = std::chrono::high_resolution_clock::now();
            #endif

            ec.extract(ec_out_indices);

            #if SPDLOG_LEVEL_DEBUG >= ACTIVE_LOG_LEVEL
                auto end_time = std::chrono::high_resolution_clock::now();
            #endif

            SPDLOG_LOGGER_DEBUG(logger, "Euclidean Cluster Extraction completed in {} ms", 
                std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count());
        }
        
        std::sort(ec_out_indices.begin(), ec_out_indices.end(),
            // Sort in descending order of cluster size
            [](const pcl::PointIndices& a, const pcl::PointIndices& b)
            {
                return a.indices.size() > b.indices.size(); 
            }
        );
        return ec_out_indices;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr IOECSegStrategy::extract(
        std::shared_ptr<spdlog::logger> logger,
        const Euclidean &param,
        const pcl::PointCloud<pcl::PointXYZ>::Ptr &input,
        const std::vector<pcl::PointIndices> &indices)
    {
        int k=std::min(static_cast<size_t>(param.io_num_candidates), indices.size());
      
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*input, indices[0].indices, centroid);
        int out_denoise_selcted = 0;
        float max_centroid_y = centroid.y(); 
        // Extract the selected denoised cluster and save it to disk.
        // This cluster would also be further processed for the region growing segmentation.
        for (int i=1; i<k; ++i)
        {
            pcl::compute3DCentroid(*input, indices[i].indices, centroid);
            if (!(centroid.y() < max_centroid_y))
            {
                out_denoise_selcted = i;
                max_centroid_y = centroid.y();
            }
        }

        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(input);
        extract.setIndices(pcl::make_shared<pcl::PointIndices>(indices[out_denoise_selcted]));
        extract.setNegative(false); // Keep only the specified indices
        auto out = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        extract.filter(*out);
        return out;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr UnderECSegStrategy::extract(
        std::shared_ptr<spdlog::logger> logger,
        const Euclidean &param,
        const pcl::PointCloud<pcl::PointXYZ>::Ptr &input,
        const std::vector<pcl::PointIndices> &indices)
    {
        // For under, we first apply the clustering algorithm to the point cloud, 
        // and then select the four clusters with the largest y coordinate based on observation.
        int num_of_segs = indices.size();
        // the feature vector is the size of the clusters
        cv::Mat feature(num_of_segs, 1, CV_32F);
        int k = 2; // number of clusters in k-means
        for (int i = 0; i < num_of_segs; ++i)
        {
            feature.at<float>(i, 0) = indices[i].indices.size();
        }
        cv::Mat labels, centers;
        cv::TermCriteria criteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 1000, 1.0);
        cv::kmeans(feature, k, labels, criteria, 3, cv::KMEANS_PP_CENTERS, centers);

        cv::Point max_loc;
        cv::minMaxLoc(centers, nullptr, nullptr, nullptr, &max_loc);
        int target = max_loc.y; // the cluster with the largest size
        std::vector<pcl::PointIndices> target_clusters;
        for (int i = 0; i < num_of_segs; ++i){
            
            if (labels.at<int>(i, 0) == target)
            {
                target_clusters.push_back(indices[i]);
            }
        }
        // sort the first clusters based on the y coordinate of the centroid
        std::sort(target_clusters.begin(), target_clusters.end(),
                  [&input](const pcl::PointIndices& a, const pcl::PointIndices& b) {
                      Eigen::Vector4f centroid_a, centroid_b;
                      pcl::compute3DCentroid(*input, a.indices, centroid_a);
                      pcl::compute3DCentroid(*input, b.indices, centroid_b);
                      // Sort in descending order of y coordinate
                      return centroid_a.y() > centroid_b.y(); 
        });
        // take the first four clusters according to the oberservation
        // The parameter four is an observation based on the point cloud data.
        int size = std::min(static_cast<size_t>(4), target_clusters.size());
        auto out = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        for(int i=0; i<size; ++i){
            *out += pcl::PointCloud<pcl::PointXYZ>(*input, target_clusters[i].indices);
        }
        return out;
    }
 
    pcl::PointCloud<pcl::PointXYZ>::Ptr RingCalibration::ecExtract(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& input,
        fs::path path,
        const std::string prefix,
        ECSegStrategy *strategy
    )
    {
        auto param = getParam().euclidean;
        auto ec_out_indices = 
            strategy->segment(getLogger(), param, system.sensor.cam_res, input);

        #if SPDLOG_LEVEL_DEBUG >= ACTIVE_LOG_LEVEL
            logger->debug("Writing the {} clusters of out denoised to: {}",
                ec_out_indices.size(), path);
            writeSegmentation<pcl::PointXYZ>(input, ec_out_indices, path, prefix + "ECSeg_", 100, logger);
            logger->debug("Saving denoised reconstruction to {}", path / (prefix + "EC_out.ply"));
            auto colored_ec_out = rm::colorizeClusters(input, ec_out_indices);
            savePLY(path / (prefix + "EC_out.ply"), *colored_ec_out);
        #endif

        return strategy->extract(getLogger(), getParam().euclidean, input, ec_out_indices);
    }

    PcPtr<PointNormal> RingCalibration::normalSegmentation(
        pcl::PointCloud<pcl::PointXYZ>::Ptr& input,
        std::filesystem::path path,
        std::string prefix,
        NormalSegStrategy *strategy)
    {   
        // normal_estimator.setRadiusSearch (system.sensor.cam_res*paramsradius_ratio);
        auto param = getParam().reg_growing;
        auto input_with_normals = 
            strategy->normalEst(input, system.sensor.cam_res*param.radius_ratio,
                               measure.ring.mid_height);
        input.reset(); // Release the memory of the input point cloud after normalestimation
        
        auto segs = strategy->segment(getLogger(), param, input_with_normals,
                                      getSystem().sensor, path, prefix);

        pcl::PointIndices::Ptr lateral_indices = pcl::make_shared<pcl::PointIndices>();
        pcl::PointIndices::Ptr base_indices = pcl::make_shared<pcl::PointIndices>();

        strategy->extract(getLogger(), param, input_with_normals, 
                         segs, lateral_indices, base_indices);

        if(auto lateral = laterals[loc]){
            pcl::copyPointCloud(*input_with_normals, *lateral_indices, *lateral);
        }
        if(auto base = bases[loc]){
            pcl::copyPointCloud(*input_with_normals, *base_indices, *base);
        }
        return input_with_normals;
    } // end normalSegmentation

    PcPtr<PointNormal> NormalSegStrategy::normalEst(
        const PcPtr<PointXYZ> &input,
        float radius,
        float mid_height)
    {
        // auto params = getParam().reg_growing;
        auto normals = pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normal_estimator;
        // set the search method for the normal estimation
        auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        tree->setInputCloud (input);
        normal_estimator.setSearchMethod (tree);
        normal_estimator.setInputCloud (input);
        normal_estimator.setRadiusSearch (radius);
        // Set all the normals point into the center of the cylinder (0, mid_height, 0)
        // later we can reverse the normals to point outside of the surface
        // which is a requirement for many applications.
        // normal_estimator.setViewPoint (0.0f, measure.ring.mid_height, 0.0f);
        normal_estimator.setViewPoint (0.0f, mid_height, 0.0f);
        // normal_estimator.setKSearch (500); 
        normal_estimator.compute (*normals);

        // Flip every normal to point AWAY from (0,cynlinder_center,0)
        for (auto& n : normals->points) {
            n.normal_x = -n.normal_x;
            n.normal_y = -n.normal_y;
            n.normal_z = -n.normal_z;
        }

        PcPtr<PointNormal> input_with_normals = pcl::make_shared<pcl::PointCloud<PointNormal>>();
        pcl::concatenateFields(*input, *normals, *input_with_normals);
        normals.reset();

        input_with_normals->points.erase(
            std::remove_if(input_with_normals->points.begin(), input_with_normals->points.end(),
                [](const pcl::PointNormal& pt) {
                    return std::isnan(pt.curvature);
                }),
            input_with_normals->points.end()
        );
        input_with_normals->width = static_cast<uint32_t>(input_with_normals->points.size());
        input_with_normals->height = 1;
        return input_with_normals;
    }

    std::vector<pcl::PointIndices> NormalSegStrategy::segment(
        std::shared_ptr<spdlog::logger> logger,
        const RegionGrowing &param,
        const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
        const SensorCfg &sensor,
        const std::filesystem::path &path,
        const std::string &prefix)
    {
        auto tree_ = pcl::make_shared<pcl::search::KdTree<pcl::PointNormal>>();

        pcl::RegionGrowing<pcl::PointNormal, pcl::PointNormal> reg;
        reg.setResidualThreshold (sensor.cam_res * param.residual_ratio);
        reg.setMinClusterSize (param.min_cluster_size);
        reg.setMaxClusterSize (input->size());
        tree_->setInputCloud (input);
        reg.setSearchMethod (tree_);
        reg.setNumberOfNeighbours (param.num_neighbors);
        reg.setInputCloud (input);
        reg.setInputNormals (input);

        float curv_thld = 0.0;
        if(param.curvature_type == OperationMode::MANUAL)
        {
            reg.setCurvatureThreshold (param.curvature_thld);
        } else if(param.curvature_type == OperationMode::AUTO)
        {
            curv_thld = getCurvThld(input, path / (prefix + "curv_clustering_visualization.ply"),
                                    param, sensor.scan_num, logger);
            if (curv_thld < 0.0f)
            {
                std::string error_msg = "Failed to determine curvature threshold automatically. "
                    "Please check the log for details or set the curvature threshold manually.";
                SPDLOG_LOGGER_ERROR(logger, error_msg);
                throw std::runtime_error(error_msg);
            }
            reg.setCurvatureThreshold (curv_thld);
            SPDLOG_LOGGER_INFO(logger, "Curvature threshold is automatically determined.");
        } else 
        {
            std::string error_msg = "Invalid curvature threshold type " +
                std::to_string(static_cast<int>(param.curvature_type)) +
                               ". Please check the configuration.";
            SPDLOG_LOGGER_ERROR(logger, error_msg);
            throw std::runtime_error(error_msg);
        }

        if(param.normal_type == OperationMode::MANUAL)
        {
            reg.setSmoothnessThreshold (param.smooth_thld);
        } else if(param.normal_type == OperationMode::AUTO)
        {
            SPDLOG_LOGGER_INFO(logger, "Normal threshold is automatically determined.");
            float normal_thld = getNormalThld(input, 
                path / (prefix + "normal_clustering_visualization.ply"), logger);
            reg.setSmoothnessThreshold (normal_thld);
            SPDLOG_LOGGER_INFO(logger, "Smoothness threshold is automatically determined.");
        } else 
        {
            std::string error_msg = "Invalid smoothness threshold type " +
                std::to_string(static_cast<int>(param.normal_type)) +
                               ". Please check the configuration.";
            SPDLOG_LOGGER_ERROR(logger, error_msg);
            throw std::runtime_error(error_msg);
        }

        std::vector <pcl::PointIndices> seg_indices;
        reg.extract (seg_indices);
        std::sort(seg_indices.begin(), seg_indices.end(),
                 // Sort in descending order of cluster size
                 [](const pcl::PointIndices& a, const pcl::PointIndices& b)
                 {
                     return a.indices.size() > b.indices.size();
                 }
        );

        // Log helper
        {
            SPDLOG_EXEC(logger, spdl::debug, visualizeCurvature(input, curv_thld, 
                path / (prefix + "curvature_binary.ply"), logger));
            SPDLOG_EXEC(logger, spdl::debug, visualizeCurvature(input, 0.0, 
                path / (prefix + "curvature_max_min.ply"), logger));
            SPDLOG_EXEC(logger, spdl::debug, visualizeNormal(input,
                path / (prefix + "normal_normalized_visualization.ply"), logger));
            
            SPDLOG_LOGGER_DEBUG(logger, "Write the {} clusters of out segmented to: {}",
                seg_indices.size(), path);
            SPDLOG_EXEC(logger, spdl::debug, 
                rm::writeSegmentation<pcl::PointNormal>(input, seg_indices,
                    path, prefix + "RGSeg_", 10, logger));
    
            SPDLOG_LOGGER_DEBUG(logger, "Saving the downsampled PC ({} points) to {}",
                          input->size(), path / (prefix + "normal.ply"));
    
            pcl::PointCloud <pcl::PointXYZRGB>::Ptr colored_cloud = reg.getColoredCloud ();
            SPDLOG_LOGGER_INFO(logger, "Saving the colored segmented point cloud to {}",
                path / (prefix + "segmented.ply"));
            SPDLOG_EXEC(logger, spdl::info, 
                savePLY(path / (prefix + "segmented.ply"), *colored_cloud));
            SPDLOG_EXEC(logger, spdl::debug, savePLY(path / (prefix + "normal.ply"), *input));
        }

        if (seg_indices.size() < 2)
        {
            std::string error_msg = "Failed to apply ECSegmentation: not enough segments"
            " found. Please check the log for details or set the curvature threshold and"
            " smoothness threshold manually.";
            SPDLOG_LOGGER_ERROR(logger, error_msg);
            throw std::runtime_error(error_msg);
        }
        
        return seg_indices;
    }
    
    void IONormalSegStrategy::extract(
        std::shared_ptr<spdlog::logger> logger,
        RegionGrowing &param,
        const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
        const std::vector<pcl::PointIndices> &indices,
        pcl::PointIndices::Ptr &lateral,
        pcl::PointIndices::Ptr &base)
    {
        // select the cluster lateral and the base
        int lateral_idx = 0, base_idx = 1;
        Eigen::Vector4f lateral_centroid, base_centroid;
        pcl::compute3DCentroid(*input, indices[lateral_idx], lateral_centroid);
        pcl::compute3DCentroid(*input, indices[base_idx], base_centroid);
        if (!(lateral_centroid.y() < base_centroid.y()))
        {
            std::swap(lateral_idx, base_idx);
        }
        lateral = pcl::make_shared<pcl::PointIndices>(indices[lateral_idx]);
        base = pcl::make_shared<pcl::PointIndices>(indices[base_idx]);
    }

    void UnderNormalSegStrategy::extract(
        std::shared_ptr<spdlog::logger> logger,
        RegionGrowing &param,
        const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
        const std::vector<pcl::PointIndices> &segs,
        pcl::PointIndices::Ptr &lateral,
        pcl::PointIndices::Ptr &base)
    {
        int num_of_segs = segs.size();
        cv::Mat feature(num_of_segs, 1, CV_32F); // the feature vector is the size oftheclusters
        // The k is set based on the observation of the point cloud data.
        // The scan from under consists of three four parts, which are separated bythe cross.
        // So the base and the lateral are separated into more smaller segments.
        // We usually have three kinds of segments, the first kind with the mostpoints,
        // which are parts of the lateral, the second kind with moderate number ofpoints, which are
        // parts of the base, and the third kind with the least number of points, which are noise.
        int k = param.cluster_size; // number of clusters in k-means
        for (int i = 0; i < num_of_segs; ++i)
        {
            feature.at<float>(i, 0) = segs[i].indices.size();
        }
        cv::Mat labels, centers;
        cv::TermCriteria criteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT,1000, 1.0);
        cv::kmeans(feature, k, labels, criteria, 3, cv::KMEANS_PP_CENTERS, centers);

        // This cluster is to discard.
        cv::Point min_loc;
        cv::minMaxLoc(centers, nullptr, nullptr, &min_loc, nullptr);
        int discard = min_loc.y; // the cluster with the smallest size
        std::vector<int> target;
        for (int i = 0; i < num_of_segs; ++i){
            
            if (labels.at<int>(i, 0) != discard)
            {
                target.push_back(i);
            }
        }

        // the feature vector is the y coordinate of the centroid
        cv::Mat feature_y(target.size(), 1, CV_32F);
        for (int i = 0; i < target.size(); ++i)
        {
            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(*input, segs[target[i]].indices, centroid);
            feature_y.at<float>(i, 0) = centroid.y();
        }
        cv::Mat labels_y, centers_y;
        cv::TermCriteria criteria_y(cv::TermCriteria::EPS + cv::TermCriteria::COUNT,1000, 10);
        // Here k=2, because we have base and lateral
        // Set the number of tries to 3, and select the best result
        cv::kmeans(feature_y, 2, labels_y, criteria_y, 3, cv::KMEANS_PP_CENTERS,centers_y);
        // The cluster with the largest y coordinate is the lateral, and the other isthe base.
        double y1 = centers_y.at<float>(0, 0);
        double y2 = centers_y.at<float>(1, 0);
        // set y1 to be the larger one, and y2 to be the smaller one.
        if(y1 < y2)
        {
            std::swap(y1, y2);
            labels_y = 1 - labels_y; // swap the labels accordingly
        }
        SPDLOG_LOGGER_INFO(logger, "Y coordinates of the lateral and base clustersare: {} and{}", y1, y2);

        for (int i = 0; i < target.size(); ++i)
        {   
            SPDLOG_LOGGER_DEBUG(logger, "The y coordinate of the segment {} is: {}, in cluster {}",
                i, feature_y.at<float>(i, 0), labels_y.at<int>(i, 0));
            
            auto & classified = labels_y.at<int>(i, 0) == 0 ? lateral : base;
            classified->indices.reserve(classified->indices.size() + segs[target[i]].indices.size());
            classified->indices.insert(
                classified->indices.end(),
                segs[target[i]].indices.begin(),
                segs[target[i]].indices.end()
            );
        }
    }
} // end namespace rm