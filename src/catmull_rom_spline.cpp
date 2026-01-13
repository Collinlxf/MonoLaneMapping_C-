#include "catmull_rom_spline.h"
#include <cmath>
#include <stdexcept>

// ==================== CatmullRomSplineBase ====================

CatmullRomSplineBase::CatmullRomSplineBase(const std::vector<Eigen::Vector3d>& control_points)
    : control_points_(control_points) {
    if (control_points.size() < 2) {
        throw std::invalid_argument("At least 2 control points are required");
    }
}

// ==================== CatmullRomSplineList ====================

CatmullRomSplineList::CatmullRomSplineList(const std::vector<Eigen::Vector3d>& control_points, double tau)
    : CatmullRomSplineBase(control_points), tau_(tau) {
    if (tau < 0.0 || tau > 1.0) {
        throw std::invalid_argument("Tau must be in the range [0, 1]");
    }
}

std::vector<Eigen::Vector3d> CatmullRomSplineList::getPoints(int points_per_segment) {
    std::vector<Eigen::Vector3d> result;
    
    if (control_points_.size() < 2) {
        return result;
    }
    
    // For each segment between control points
    for (size_t i = 0; i < control_points_.size() - 1; ++i) {
        // Get 4 control points for this segment
        Eigen::Vector3d p0, p1, p2, p3;
        
        // p0: previous point (or duplicate first point)
        p0 = (i == 0) ? control_points_[i] : control_points_[i - 1];
        
        // p1, p2: current segment endpoints
        p1 = control_points_[i];
        p2 = control_points_[i + 1];
        
        // p3: next point (or duplicate last point)
        p3 = (i == control_points_.size() - 2) ? control_points_[i + 1] : control_points_[i + 2];
        
        // Generate points along this segment
        for (int j = 0; j < points_per_segment; ++j) {
            double t = static_cast<double>(j) / points_per_segment;
            result.push_back(interpolateSegment(p0, p1, p2, p3, t));
        }
    }
    
    // Add the final point
    result.push_back(control_points_.back());
    std::cout << "Generated " << result.size() << " points using Catmull-Rom Spline with tau=" << tau_ << std::endl;
    
    return result;
}

Eigen::Vector3d CatmullRomSplineList::interpolateSegment(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& p2,
    const Eigen::Vector3d& p3,
    double t) {
    
    // Catmull-Rom basis matrix with tension parameter
    // Standard Catmull-Rom uses tau = 0.5
    double t2 = t * t;
    double t3 = t2 * t;
    
    // Catmull-Rom matrix coefficients
    Eigen::Vector4d basis;
    basis(0) = -tau_ * t3 + 2.0 * tau_ * t2 - tau_ * t;
    basis(1) = (2.0 - tau_) * t3 + (tau_ - 3.0) * t2 + 1.0;
    basis(2) = (tau_ - 2.0) * t3 + (3.0 - 2.0 * tau_) * t2 + tau_ * t;
    basis(3) = tau_ * t3 - tau_ * t2;
    
    return basis(0) * p0 + basis(1) * p1 + basis(2) * p2 + basis(3) * p3;
}

// ==================== CentripetalCatmullRomSpline ====================

CentripetalCatmullRomSpline::CentripetalCatmullRomSpline(
    const std::vector<Eigen::Vector3d>& control_points, double alpha)
    : CatmullRomSplineBase(control_points), alpha_(alpha) {
    if (alpha < 0.0 || alpha > 1.0) {
        throw std::invalid_argument("Alpha must be in the range [0, 1]");
    }
}

std::vector<Eigen::Vector3d> CentripetalCatmullRomSpline::getPoints(int points_per_segment) {
    std::vector<Eigen::Vector3d> result;
    
    if (control_points_.size() < 2) {
        return result;
    }
    
    // For each segment between control points
    for (size_t i = 0; i < control_points_.size() - 1; ++i) {
        // Get 4 control points for this segment
        Eigen::Vector3d p0, p1, p2, p3;
        
        // p0: previous point (or duplicate first point)
        p0 = (i == 0) ? control_points_[i] : control_points_[i - 1];
        
        // p1, p2: current segment endpoints
        p1 = control_points_[i];
        p2 = control_points_[i + 1];
        
        // p3: next point (or duplicate last point)
        p3 = (i == control_points_.size() - 2) ? control_points_[i + 1] : control_points_[i + 2];
        
        // Generate points along this segment
        for (int j = 0; j < points_per_segment; ++j) {
            double t = static_cast<double>(j) / points_per_segment;
            result.push_back(interpolateSegment(p0, p1, p2, p3, t));
        }
    }
    
    // Add the final point
    result.push_back(control_points_.back());
    
    return result;
}

double CentripetalCatmullRomSpline::getT(double t, double alpha, 
                                          const Eigen::Vector3d& p0, 
                                          const Eigen::Vector3d& p1) {
    double d = (p1 - p0).norm();
    return std::pow(d, alpha) + t;
}

Eigen::Vector3d CentripetalCatmullRomSpline::interpolateSegment(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& p2,
    const Eigen::Vector3d& p3,
    double t) {
    
    // Calculate knot sequence based on centripetal parameterization
    double t0 = 0.0;
    double t1 = getT(t0, alpha_, p0, p1);
    double t2 = getT(t1, alpha_, p1, p2);
    double t3 = getT(t2, alpha_, p2, p3);
    
    // Remap t to the interval [t1, t2]
    double tt = t1 + t * (t2 - t1);
    
    // Avoid division by zero
    if (std::abs(t2 - t1) < 1e-10) {
        return p1;
    }
    
    // Barry and Goldman's pyramidal formulation
    Eigen::Vector3d A1 = (t1 - tt) / (t1 - t0) * p0 + (tt - t0) / (t1 - t0) * p1;
    Eigen::Vector3d A2 = (t2 - tt) / (t2 - t1) * p1 + (tt - t1) / (t2 - t1) * p2;
    Eigen::Vector3d A3 = (t3 - tt) / (t3 - t2) * p2 + (tt - t2) / (t3 - t2) * p3;
    
    Eigen::Vector3d B1 = (t2 - tt) / (t2 - t0) * A1 + (tt - t0) / (t2 - t0) * A2;
    Eigen::Vector3d B2 = (t3 - tt) / (t3 - t1) * A2 + (tt - t1) / (t3 - t1) * A3;
    
    Eigen::Vector3d C = (t2 - tt) / (t2 - t1) * B1 + (tt - t1) / (t2 - t1) * B2;
    
    return C;
}
