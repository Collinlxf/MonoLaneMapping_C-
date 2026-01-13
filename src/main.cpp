#include "catmull_rom_spline.h"
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <fstream>
#include <sstream>

// Function to save data for Python plotting (since C++ plotting is complex)
void saveDataForPlotting(const std::string& filename,
                        const std::vector<Eigen::Vector3d>& lane_points,
                        const std::vector<Eigen::Vector3d>& control_points,
                        const std::vector<Eigen::Vector3d>& cr_05_points,
                        const std::vector<Eigen::Vector3d>& cr_01_points,
                        const std::vector<Eigen::Vector3d>& ccr_05_points) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }
    
    // Write header
    file << "type,x,y,z\n";
    
    // Write lane points
    for (const auto& p : lane_points) {
        file << "lane," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }
    
    // Write control points
    for (const auto& p : control_points) {
        file << "control," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }
    
    // Write Catmull-Rom tau=0.5 points
    for (const auto& p : cr_05_points) {
        file << "cr_05," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }
    
    // Write Catmull-Rom tau=0.1 points
    for (const auto& p : cr_01_points) {
        file << "cr_01," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }
    
    // Write Centripetal Catmull-Rom alpha=0.5 points
    for (const auto& p : ccr_05_points) {
        file << "ccr_05," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }
    
    file.close();
    std::cout << "Saved data to: " << filename << std::endl;
}

// Function to create a Python script for plotting
void createPlotScript(const std::string& script_filename, const std::string& data_filename) {
    std::ofstream file(script_filename);
    if (!file.is_open()) {
        std::cerr << "Failed to create plot script: " << script_filename << std::endl;
        return;
    }
    
    file << R"(#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt

# Read data
data = pd.read_csv(')" << data_filename << R"(')

# Create figure
plt.figure(figsize=(20, 12))

# Plot lane points
lane_data = data[data['type'] == 'lane']
plt.plot(lane_data['x'], lane_data['y'], 'y.', markersize=2, label='lane points', alpha=0.5)

# Plot Catmull-Rom results
cr_05_data = data[data['type'] == 'cr_05']
plt.plot(cr_05_data['x'], cr_05_data['y'], 'b.-', linewidth=2, markersize=3, label='catmull-rom tau=0.5')

cr_01_data = data[data['type'] == 'cr_01']
plt.plot(cr_01_data['x'], cr_01_data['y'], 'g.-', linewidth=2, markersize=3, label='catmull-rom tau=0.1')

ccr_05_data = data[data['type'] == 'ccr_05']
plt.plot(ccr_05_data['x'], ccr_05_data['y'], 'c.-', linewidth=2, markersize=3, label='centripetal catmull-rom alpha=0.5')

# Plot control points
control_data = data[data['type'] == 'control']
plt.plot(control_data['x'], control_data['y'], 'o', color='orange', markersize=8, label='control points')

plt.title('Curve Fitting Comparison: Catmull-Rom Splines (C++)', fontsize=16)
plt.xlabel('X', fontsize=14)
plt.ylabel('Y', fontsize=14)
plt.legend(prop={'size': 12}, loc='best')
plt.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('catmull_rom_comparison.png', dpi=150)
print('Saved plot to catmull_rom_comparison.png')
)";
    
    file.close();
    std::cout << "Created plot script: " << script_filename << std::endl;
}

int main(int argc, char** argv) {
    std::cout << "=== Catmull-Rom Spline Demo ===" << std::endl;
    
    // Determine the data directory
    std::string data_dir = "../examples/data/";
    if (argc > 1) {
        data_dir = std::string(argv[1]) + "/";
    }
    
    // Load lane point cloud
    std::string lane_pcd_file = data_dir + "lane.pcd";
    std::string lane_selected_file = data_dir + "lane_selected.pcd";
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr lane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr control_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    
    // Load lane points
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(lane_pcd_file, *lane_cloud) == -1) {
        std::cerr << "Couldn't read file: " << lane_pcd_file << std::endl;
        std::cerr << "Usage: " << argv[0] << " [path_to_MonoLaneMapping]" << std::endl;
        return -1;
    }
    std::cout << "Loaded " << lane_cloud->points.size() << " lane points from " << lane_pcd_file << std::endl;
    
    // Load control points
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(lane_selected_file, *control_cloud) == -1) {
        std::cerr << "Couldn't read file: " << lane_selected_file << std::endl;
        return -1;
    }
    std::cout << "Loaded " << control_cloud->points.size() << " control points from " << lane_selected_file << std::endl;
    
    // Convert PCL points to Eigen vectors
    std::vector<Eigen::Vector3d> lane_points;
    for (const auto& point : lane_cloud->points) {
        lane_points.push_back(Eigen::Vector3d(point.x, point.y, point.z));
    }
    
    std::vector<Eigen::Vector3d> control_points;
    for (const auto& point : control_cloud->points) {
        control_points.push_back(Eigen::Vector3d(point.x, point.y, point.z));
    }
    
    std::cout << "\n=== Computing Catmull-Rom Splines ===" << std::endl;
    
    // Create Catmull-Rom spline with tau=0.5
    std::cout << "Computing Catmull-Rom spline with tau=0.5..." << std::endl;
    CatmullRomSplineList cr_spline_05(control_points, 0.5);
    std::vector<Eigen::Vector3d> cr_05_points = cr_spline_05.getPoints(20);
    std::cout << "Generated " << cr_05_points.size() << " points" << std::endl;
    
    // Create Catmull-Rom spline with tau=0.1
    std::cout << "Computing Catmull-Rom spline with tau=0.1..." << std::endl;
    CatmullRomSplineList cr_spline_01(control_points, 0.1);
    std::vector<Eigen::Vector3d> cr_01_points = cr_spline_01.getPoints(20);
    std::cout << "Generated " << cr_01_points.size() << " points" << std::endl;
    
    // Create Centripetal Catmull-Rom spline with alpha=0.5
    std::cout << "Computing Centripetal Catmull-Rom spline with alpha=0.5..." << std::endl;
    CentripetalCatmullRomSpline ccr_spline_05(control_points, 0.5);
    std::vector<Eigen::Vector3d> ccr_05_points = ccr_spline_05.getPoints(20);
    std::cout << "Generated " << ccr_05_points.size() << " points" << std::endl;
    
    // Save data for plotting
    std::cout << "\n=== Saving Results ===" << std::endl;
    std::string output_data = "catmull_rom_data.csv";
    saveDataForPlotting(output_data, lane_points, control_points, 
                       cr_05_points, cr_01_points, ccr_05_points);
    
    // Create Python plotting script
    std::string plot_script = "plot_results.py";
    createPlotScript(plot_script, output_data);
    
    std::cout << "\n=== Done ===" << std::endl;
    std::cout << "To generate the plot, run: python3 " << plot_script << std::endl;
    
    return 0;
}
