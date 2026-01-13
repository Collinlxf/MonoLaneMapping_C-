#ifndef CATMULL_ROM_SPLINE_H
#define CATMULL_ROM_SPLINE_H

#include <vector>
#include <Eigen/Core>
#include <iostream>

/**
 * @brief Base class for Catmull-Rom spline interpolation
 */
class CatmullRomSplineBase {
public:
    CatmullRomSplineBase(const std::vector<Eigen::Vector3d>& control_points);
    virtual ~CatmullRomSplineBase() = default;

    /**
     * @brief Get interpolated points on the spline
     * @param points_per_segment Number of points to generate per segment
     * @return Vector of interpolated 3D points
     */
    virtual std::vector<Eigen::Vector3d> getPoints(int points_per_segment = 20) = 0;

protected:
    std::vector<Eigen::Vector3d> control_points_;
    
    /**
     * @brief Interpolate a single segment between 4 control points
     * @param p0, p1, p2, p3 Four consecutive control points
     * @param t Parameter in [0, 1]
     * @return Interpolated point at parameter t
     */
    virtual Eigen::Vector3d interpolateSegment(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& p1,
        const Eigen::Vector3d& p2,
        const Eigen::Vector3d& p3,
        double t) = 0;
};

/**
 * @brief Catmull-Rom spline with uniform parameterization
 * This is the standard Catmull-Rom spline with a tension parameter tau
 */
class CatmullRomSplineList : public CatmullRomSplineBase {
public:
    CatmullRomSplineList(const std::vector<Eigen::Vector3d>& control_points, double tau = 0.5);
    
    std::vector<Eigen::Vector3d> getPoints(int points_per_segment = 20) override;
    
    void setTau(double tau) { tau_ = tau; }
    double getTau() const { return tau_; }

protected:
    double tau_;  // Tension parameter (0 = no tension, 0.5 = standard Catmull-Rom, 1 = tight)
    
    Eigen::Vector3d interpolateSegment(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& p1,
        const Eigen::Vector3d& p2,
        const Eigen::Vector3d& p3,
        double t) override;
};

/**
 * @brief Centripetal Catmull-Rom spline
 * Uses centripetal parameterization which avoids loops and self-intersections
 */
class CentripetalCatmullRomSpline : public CatmullRomSplineBase {
public:
    CentripetalCatmullRomSpline(const std::vector<Eigen::Vector3d>& control_points, double alpha = 0.5);
    
    std::vector<Eigen::Vector3d> getPoints(int points_per_segment = 20) override;
    
    void setAlpha(double alpha) { alpha_ = alpha; }
    double getAlpha() const { return alpha_; }

protected:
    double alpha_;  // Parameterization parameter (0 = uniform, 0.5 = centripetal, 1.0 = chordal)
    
    Eigen::Vector3d interpolateSegment(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& p1,
        const Eigen::Vector3d& p2,
        const Eigen::Vector3d& p3,
        double t) override;
    
    /**
     * @brief Calculate parameter value based on distance
     */
    double getT(double t, double alpha, const Eigen::Vector3d& p0, const Eigen::Vector3d& p1);
};

#endif // CATMULL_ROM_SPLINE_H
