#pragma once

#include <string>
#include <filesystem>
#include <iostream>
#include "3rdparty/mini_enum.hpp"
#include "3rdparty/enum_array.hpp"
namespace RingMeasure{

    using mini_enum::enum_name;

    /// @brief Scan location options relative to the measurement setup.
    enum class ScanLocation
    {
        /// Scan taken from the inner side of the ring
        In,
        /// Scan taken from the outer side of the ring
        Out,
        /// Scan taken from underneath the ring
        Under,
        /// Total number of scan locations
        NUM
    };

    /**
     * @brief Array of all scan locations.
     */
    constexpr EnumArray<ScanLocation, ScanLocation> SCAN_LOCS = {
        ScanLocation::In,
        ScanLocation::Out,
        ScanLocation::Under
    };
    
    /**
     * @brief Ellipse axis types for measurement calculations.
     */
    enum class AxisType
    {
        /// Major axis of the ellipse
        MAJOR,
        /// Minor axis of the ellipse
        MINOR,
        NUM
    };

    /// @brief Types of manufacturing rings being measured.
    enum class RingType
    {
        /// Glatter ring
        GR,
        /// Flanch ring
        FR,
        /// Radreifen
        RR,
        NUM,
    };

    /// @brief Types of processing operations applied.
    enum class ProcessType
    {   
        /// Rotation calibration process type.
        ROT, 
        /// Translation calibration process type.
        TRANS,
        NUM
    };

    /// @brief Execution phase types for the workflow.
    enum class PhaseType
    {
        /// Calibration phase
        CALI,
        /// Verification phase
        VERI,
        NUM
    };

    /**
     * @brief Configuration parameters for hardware sensors.
     */
    struct SensorCfg
    {
        int scan_num;       ///< Total number of scans, 360
        int scan_res;       ///< Scan resolution of a line, 3200
        int valid_len;      ///< Valid data length threshold, 720
        float z_pitch;      ///< Z-axis pitch distance
        float z_oft;        ///< Z-axis offset value
        float pitch_scale;
        float pitch_offset;
        float cam_res;      ///< Camera resolution
        float x_pitch;      ///< X-axis pitch distance
        std::string unit;   ///< Measurement unit string (e.g., mm)
        float mount_height; ///< Physical mounting height of the sensor relative to the camera.
                            ///< Not the height of the roll table.
    };

    /**
     * @brief A simple 2D point structure with basic vector operators.
     */
    struct Point2f {
        float x;
        float y;

        Point2f() = default;
        Point2f(const Point2f &val) = default;
        Point2f(float x_, float y_) : x(x_), y(y_) {}

        friend Point2f operator+(const Point2f& lhs, const Point2f& rhs)
        {
            return Point2f{lhs.x + rhs.x, lhs.y + rhs.y};
        }
        friend Point2f operator-(const Point2f& lhs, const Point2f& rhs)
        {
            return Point2f{lhs.x - rhs.x, lhs.y - rhs.y};
        }
        Point2f& operator+=(const Point2f& rhs)
        {
            this->x += rhs.x;
            this->y += rhs.y;
            return *this;
        }
        Point2f& operator-=(const Point2f& rhs)
        {
            this->x -= rhs.x;
            this->y -= rhs.y;
            return *this;
        }
    };

    /**
     * @brief Configuration parameters for individual scan nodes.
     */    
    struct ScanCfg
    {
        float view_angle; ///< View angle (va) in degrees
        float angle_corr; ///< Angle correction offset
        Point2f pos_corr; ///< Position correction offset (X, Y)
        ScanCfg() = default;
        ScanCfg(const ScanCfg &val) = default;
        ScanCfg(float va, float ac, Point2f pc) : view_angle(va), angle_corr(ac), pos_corr(pc) {}
    };

    /**
     * @brief System configuration parameters for the robot setup.
     */    
    struct RobotCfg
    {    
        /**< Array of scan configurations per location */
        EnumArray<ScanLocation, ScanCfg> scans;
        Point2f arm;                    ///< Robot arm coordinate offset
        float dist;                     ///< Operating distance parameter
        float table_h;                  ///< Roll table height configuration
        float wedge_h;                  ///< Wedge height configuration
        ///< This is 10mm accoring to the measurement.
        ///< Confirm with the manufacturer for the exact value.
    };

    /**
     * @brief Global system configuration holding robot and sensor specifications.
     */
    struct SystemCfg
    {
        RobotCfg robot;   ///< Robot configuration parameters
        SensorCfg sensor; ///< Sensor configuration parameters
    };

    /**
     * @brief File paths and collection names for images.
     */
    struct ImgCfg 
    {
        std::filesystem::path path;    ///< Base path for image files
        EnumArray<ScanLocation, std::string> imgs;
        ///< Standard image filenames per location
        EnumArray<ScanLocation, std::string> luma_imgs;
        ///< Luminance image filenames per location
    };
    
    /**
     * @brief Specifications of the target ring being processed.
     */
    struct RingCfg
    {
        std::string spk_form; ///< Spoke form description
        bool isTured;         ///< Flag indicating if the ring is turned
        std::string type;     ///< Type description string
        float mke_top;        ///< Top measurement height
        float mke_btm;        ///< Bottom measurement height
        float mke_mid;        ///< Middle measurement height
        float dI;             ///< Inner diameter configuration
        float dA;             ///< Outer diameter configuration
        float h;              ///< Height configuration
        float mid_height;     ///< Middle height of the scan
    };

    /**
     * @brief Comprehensive configuration for measurement routines.
     */
    struct MeasureCfg
    {
        ImgCfg img;                     ///< Image configuration and paths
        RingCfg ring;                   ///< Target ring parameters
        EnumArray<ScanLocation, Point2f> robot_pos; ///< Robot coordinate positions per location
    };

    /**
     * @brief Loads measurement configuration settings from an INI file.
     * 
     * @param measure_cfg Path to the measurement configuration file.
     * @param measure Reference to the MeasureCfg structure to populate.
     */
    void loadMeasureConfig(const std::filesystem::path& measure_cfg, struct MeasureCfg& measure);

    /**
     * @brief Loads system configuration settings from an INI file.
     * 
     * @param sys_cfg Path to the system configuration file.
     * @param sys Reference to the SystemCfg structure to populate.
     */
    void loadSystemConfig(const std::filesystem::path& sys_cfg, struct SystemCfg& sys);

    /**
     * @brief Dumps current system configuration settings to an INI file.
     * If the file is setting to "stdout", the parameters will be printed to the console
     * instead of being written to a file.
     * 
     * @param sys_cfg Path to the target output configuration file.
     * @param sys Constant reference to the SystemCfg structure to write.
     */
    void dumpConfig(const std::filesystem::path& sys_cfg,
                    const struct SystemCfg& sys);
    /**
     * @brief Dumps correction parameters to an INI file.
     * If the file is set to "stdout", the parameters will be printed to the console
     * instead of being written to a file.
     * 
     * @param correction_cfg Path to the target output configuration file.
     * @param scans Array of scan configurations.
     * @param mode File open mode.
     */
    void dumpCorrection(const std::filesystem::path& correction_cfg,
                        const EnumArray<ScanLocation, ScanCfg>& scans,
                        std::ios_base::openmode mode = std::ios_base::out);
}