#pragma once

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/extract_indices.h>

#include "param.hpp"
#include "config.hpp"

namespace RingMeasure {
    /**
     * @brief Abstract strategy interface for Euclidean clustering.
     * @details Strategy pattern.
     */
    struct ECSegStrategy {
        /**
         * @brief Segments the input point cloud using Euclidean clustering.
         * @param logger Shared pointer to the logger.
         * @param param Configuration parameters for Euclidean clustering.
         * @param cam_res Camera resolution parameter for clustering tolerance.
         * @param input Pointer to the source XYZ point cloud.
         * @return Vector of point index clusters representing segmented objects.
         */
        virtual std::vector<pcl::PointIndices>
        segment(std::shared_ptr<spdlog::logger> logger,
                const Euclidean &param,
                float cam_res,
                const pcl::PointCloud<pcl::PointXYZ>::Ptr &input);

        /**
         * @brief Extracts points from the input point cloud based on the provided indices.
         * @param logger Shared pointer to the logger.
         * @param param Configuration parameters for Euclidean clustering.
         * @param input Pointer to the source XYZ point cloud.
         * @param ec_out_indices Vector of point index clusters to be extracted.
         * @return Pointer to the extracted point cloud.
         */
        virtual pcl::PointCloud<pcl::PointXYZ>::Ptr
        extract(std::shared_ptr<spdlog::logger> logger,
                const Euclidean &param,
                const pcl::PointCloud<pcl::PointXYZ>::Ptr &input,
                const std::vector<pcl::PointIndices> &ec_out_indices) = 0;
    };

    struct IOECSegStrategy : public ECSegStrategy {
        pcl::PointCloud<pcl::PointXYZ>::Ptr
        extract(std::shared_ptr<spdlog::logger> logger,
                const Euclidean &param,
                const pcl::PointCloud<pcl::PointXYZ>::Ptr &input,
                const std::vector<pcl::PointIndices> &ec_out_indices) override;
    };

    struct UnderECSegStrategy : public ECSegStrategy {
        pcl::PointCloud<pcl::PointXYZ>::Ptr
        extract(std::shared_ptr<spdlog::logger> logger,
                const Euclidean &param,
                const pcl::PointCloud<pcl::PointXYZ>::Ptr &input,
                const std::vector<pcl::PointIndices> &ec_out_indices) override;
    };

    /**
     * @brief Abstract strategy interface for normal estimation, segmentation, and surface extraction.
     * @details Strategy pattern.
     */
    struct NormalSegStrategy {
        /**
         * @brief Estimates surface normals for the input point cloud.
         * @param cloud Pointer to the source XYZ point cloud.
         * @param radius Search radius used for normal estimation.
         * @param mid_height Reference mid-height value for normal orientation.
         * @return Pointer to the point cloud populated with estimated normals.
         */
        virtual pcl::PointCloud<pcl::PointNormal>::Ptr
        normalEst(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
                  float radius, float mid_height);

        /**
         * @brief Segments the point cloud with normals using region growing.
         * @param logger Shared pointer to the logger.
         * @param param Configuration parameters for region growing segmentation.
         * @param input Pointer to the input point cloud with normals.
         * @param sensor Sensor configuration parameters.
         * @param path Export directory path for intermediate or debug outputs.
         * @param prefix Filename prefix for exported files.
         * @return Vector of point index clusters representing segmented regions.
         */
        virtual std::vector <pcl::PointIndices>
        segment(std::shared_ptr<spdlog::logger> logger,
                const RegionGrowing &param,
                const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
                const SensorCfg &sensor,
                const std::filesystem::path &path,
                const std::string &prefix);

        /**
         * @brief Extracts lateral and base indices from the segmented point cloud.
         * @param logger Shared pointer to the logger.
         * @param param Region growing parameters.
         * @param input Input point cloud with normals.
         * @param segs Vector of point indices for each segment.
         * @param lateral Pointer to the lateral indices.
         * @param base Pointer to the base indices.
         */
        virtual void 
        extract(std::shared_ptr<spdlog::logger> logger,
                RegionGrowing &param,
                const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
                const std::vector<pcl::PointIndices> &segs,
                pcl::PointIndices::Ptr &lateral,
                pcl::PointIndices::Ptr &base) = 0;
    };

    struct IONormalSegStrategy : public NormalSegStrategy {
        void 
        extract(std::shared_ptr<spdlog::logger> logger,
                RegionGrowing &param,
                const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
                const std::vector<pcl::PointIndices> &indices,
                pcl::PointIndices::Ptr &lateral,
                pcl::PointIndices::Ptr &base) override;
    };

    struct UnderNormalSegStrategy : public NormalSegStrategy {
        void 
        extract(std::shared_ptr<spdlog::logger> logger,
                RegionGrowing &param,
                const pcl::PointCloud<pcl::PointNormal>::Ptr &input,
                const std::vector<pcl::PointIndices> &indices,
                pcl::PointIndices::Ptr &lateral,
                pcl::PointIndices::Ptr &base) override;
    };

}
