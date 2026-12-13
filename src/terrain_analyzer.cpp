#include "terrain_analyzer/terrain_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace terrain_analyzer
{
    TerrainResult TerrainAnalyzer::analyze(
        const std::vector<Eigen::Vector3d> & points,
        double grid_center_x,
        double grid_center_y
    )
    {
        TerrainResult result;
   
        //点太少，无法进行可靠PCA
        if (points.size() < 3) {
            return result;
        }
        for(const auto & point : points)
        {
            if(!point.allFinite())
            {
                return result;
            }
        }

        //计算质心
        const Eigen::Vector3d centroid = computeCentroid(points);
        if(!centroid.allFinite())
        {
            return result;
        }
        //计算协方差矩阵
        const Eigen::Matrix3d covariance = computeCovariance(points,centroid);
        if(!covariance.allFinite())
        {
            return result;
        }
        if(covariance.trace() < 1e-12)
        {
            return result;
        }

        //PCA
        Eigen::Vector3d eigenvalues;
        Eigen::Matrix3d eigenvectors;

        if (!computePCA(covariance,eigenvalues,eigenvectors))
        {
            return result;
        }

        result.lambda1 = eigenvalues(2);
        result.lambda2 = eigenvalues(1);
        result.lambda3 = eigenvalues(0);

        if(eigenvalues(2) <= 1e-12)
        {
            return result;
        }

        if(eigenvalues(1) <= eigenvalues(2) * 1e-6)
        {
            return result;
        }

        Eigen::Vector3d normal = eigenvectors.col(0);
        if(!normal.allFinite() || normal.norm() < 1e-12)
        {
            return result;
        }
        normal.normalize();

        if(normal.z() < 0.0)
        {
            normal = -normal;
        }
        result.normal = normal;
        

        //坡度
        result.slope = computeSlope(result.normal);

        //PCA几何特征
        result.linearity = computeLinearity(eigenvalues);
        result.planarity = computePlanarity(eigenvalues);
        result.scattering = computeScattering(eigenvalues);

        //高度统计
        computeHeightStatistics(points,result.mean_height,result.height_std);

        //地面高度估计
        result.ground_valid = computeGroundHeight(points, grid_center_x, grid_center_y, result.ground_height, result.ground_a, result.ground_b, result.ground_c);

        //PCA平面残差统计
        computeResidualStatistics(points,centroid,result.normal,result.residual_mean,result.residual_std,result.outlier_ratio);

        if(!result.normal.allFinite() || !std::isfinite(result.slope) || !std::isfinite(result.linearity) || !std::isfinite(result.planarity) || !std::isfinite(result.scattering) || !std::isfinite(result.mean_height) || !std::isfinite(result.height_std) || !std::isfinite(result.residual_mean) || !std::isfinite(result.residual_std) || !std::isfinite(result.outlier_ratio))
        {
            return result;
        }
        result.valid = true;  
        return result;
    }
    
    //质心计算
    Eigen::Vector3d TerrainAnalyzer::computeCentroid(
        const std::vector<Eigen::Vector3d> & points
    )
    {
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        
        for (const auto & point : points)
        {
            centroid += point;
        }
        centroid /= static_cast<double>(points.size());

        return centroid;
    }
    //协方差矩阵
    Eigen::Matrix3d TerrainAnalyzer::computeCovariance(
        const std::vector<Eigen::Vector3d> & points,
        const Eigen::Vector3d & centroid
    )
    {
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();

        for (const auto & point :points){
            const Eigen::Vector3d diff = point - centroid;

            covariance += diff * diff.transpose();
        }
        covariance /= static_cast<double>(points.size());

        return covariance;
    }
    //PCA
    bool TerrainAnalyzer::computePCA(
        const Eigen::Matrix3d & covariance,
        Eigen::Vector3d & eigenvalues,
        Eigen::Matrix3d & eigenvectors
    )
    {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>
          solver(covariance);
        
        if (solver.info() != Eigen::Success)
        {
            return false;
        }
        eigenvalues = solver.eigenvalues();
        eigenvectors = solver.eigenvectors();

        if(!eigenvalues.allFinite() || !eigenvectors.allFinite())
        {
            return false;
        }
        if(eigenvalues(0) < -1e-9)
        {
            return false;
        }
        eigenvalues = eigenvalues.cwiseMax(0.0);

        return true;
    }
    //坡度计算
    double TerrainAnalyzer::computeSlope(
        const Eigen::Vector3d & normal
    )
    {
        const Eigen::Vector3d n = normal.normalized();

        const double nz = std::clamp(
            std::abs(n.z()),
            0.0,
            1.0
        );
        return std::acos(nz);
    }

    //Linear
    double TerrainAnalyzer::computeLinearity(
        const Eigen::Vector3d & eigenvalues
    )
    {
        const double lambda1 = eigenvalues(2);
        const double lambda2 = eigenvalues(1);

        if (lambda1 < 1e-12){
            return 0.0;
        }
        return(lambda1 - lambda2) / lambda1;
    }
    //Planarity
    double TerrainAnalyzer::computePlanarity(
        const Eigen::Vector3d & eigenvalues
    )
    {
        const double lambda1 = eigenvalues(2);
        const double lambda2 = eigenvalues(1);
        const double lambda3 = eigenvalues(0);

        if (lambda1 < 1e-12){
            return 0.0;
        }
        return (lambda2 - lambda3) / lambda1;
    }
    //Scattering
    double TerrainAnalyzer::computeScattering(
        const Eigen::Vector3d & eigenvalues
    )
    {
        const double lambda1 = eigenvalues(2);
        const double lambda3 = eigenvalues(0);

        if (lambda1 < 1e-12){
            return 0.0;
        }
        return lambda3 / lambda1;
    }

    //高度统计
    void TerrainAnalyzer::computeHeightStatistics(
        const std::vector<Eigen::Vector3d> & points,
        double & mean,
        double & stddev
    )
    {
        mean = 0.0;
        stddev = 0.0;

        if (points.empty()){
            return;
        }
        
        for (const auto & point : points){
            mean += point.z();
        }
        mean /= static_cast<double>(points.size());
        double variance = 0.0;

        for (const auto & point : points){
            const double diff = point.z() - mean;

            variance += diff * diff;
        }
        variance /=static_cast<double>(points.size());
        
        stddev = std::sqrt(variance);
    }

    bool TerrainAnalyzer::computeGroundHeight(
        const std::vector<Eigen::Vector3d> & points,
        double grid_center_x,
        double grid_center_y,
        double & ground_height,
        double & ground_a,
        double & ground_b,
        double & ground_c 
    )
    {
        //初始化输出参数，确保失败时不会残留旧数据
        ground_height = 0.0;
        ground_a = 0.0;
        ground_b = 0.0;
        ground_c = 0.0;

        if(points.size() <6)
        {
            return false;
        }

        std::vector<Eigen::Vector3d> sorted_points;
        sorted_points.reserve(points.size());

        for(const auto & point : points)
        {
            if(point.allFinite())
            {
                sorted_points.push_back(point);
            }
        }
        if(sorted_points.size() < 6)
        {
            return false;
        }

        std::sort(
            sorted_points.begin(),
            sorted_points.end(),
            [](const Eigen::Vector3d & a, const Eigen::Vector3d & b)
            {
                return a.z() < b.z();
            }
        );
        const std::size_t candidate_count = std::max<std::size_t>(6, static_cast<std::size_t>(std::ceil(sorted_points.size() * 0.4)));

        if(candidate_count > sorted_points.size())
        {
            return false;
        }

        //检查地面候选点在XY平面上的空间分布
        Eigen::Vector2d xy_centroid = Eigen::Vector2d::Zero();
        for(std::size_t i = 0; i < candidate_count; ++i)
        {
            xy_centroid.x() += sorted_points[i].x();
            xy_centroid.y() += sorted_points[i].y();
        }
        xy_centroid /= static_cast<double>(candidate_count);

        Eigen::Matrix2d xy_covariance = Eigen::Matrix2d::Zero();
        for(std::size_t i = 0; i < candidate_count; ++i)
        {
            const Eigen::Vector2d diff(sorted_points[i].x() - xy_centroid.x(), sorted_points[i].y() - xy_centroid.y());

            xy_covariance += diff * diff.transpose();
        }
        xy_covariance /= static_cast<double>(candidate_count);

        const double center_distance = std::hypot(xy_centroid.x() - grid_center_x, xy_centroid.y() - grid_center_y);
        if(center_distance > 0.20)
        {
            return false;
        }

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(xy_covariance);
        if(xy_solver.info() != Eigen::Success || !xy_solver.eigenvalues().allFinite() || xy_solver.eigenvalues()(0) < 0.0025)
        {
            return false;
        }

        Eigen::MatrixXd A(candidate_count, 3);
        Eigen::VectorXd B(candidate_count);

        for(std::size_t i = 0; i < candidate_count; ++i)
        {
            const auto & point = sorted_points[i];

            A(i, 0) = point.x();
            A(i, 1) = point.y();
            A(i, 2) = 1.0;

            B(i) = point.z();
        }

        const Eigen::Vector3d coefficients = A.colPivHouseholderQr().solve(B);
        if(!coefficients.allFinite())
        {
            return false;
        }

        const double a = coefficients(0);
        const double b = coefficients(1);
        const double c = coefficients(2);

        const double slope = std::atan(std::sqrt(a * a + b * b));
        if(!std::isfinite(slope) || slope > 35.0 * M_PI / 180.0)
        {
            return false;
        }

        double squared_error = 0.0;
        double max_error = 0.0;

        for(std::size_t i = 0; i < candidate_count; ++i)
        {
            const auto & point = sorted_points[i];
            const double predicted_z = a * point.x() + b * point.y() + c;
            const double error = std::abs(point.z() - predicted_z);

            squared_error += error * error;
            max_error = std::max(max_error, error);
        }

        if(max_error > 0.10)
        {
            return false;
        }
 
        const double rmse = std::sqrt(squared_error / static_cast<double>(candidate_count));
        if(!std::isfinite(rmse) || rmse > 0.06)
        {
            return false;
        }

        const double candidate_ground_height = a * grid_center_x + b * grid_center_y + c;
        if(!std::isfinite(candidate_ground_height))
        {
            return false;
        }
        //计算候选地面点的平均高度
        double mean_candidate_z = 0.0;
        for(std::size_t i = 0; i < candidate_count; ++i)
        {
            mean_candidate_z += sorted_points[i].z();
        }
        mean_candidate_z /= static_cast<double>(candidate_count);

        //防止栅格中心地面高度偏离候选点过远
        if(std::abs(candidate_ground_height - mean_candidate_z) > 0.20)
        {
            return false;
        }

        //所有验证通过后，才保存有效地面平面参数
        ground_a = a;
        ground_b = b;
        ground_c = c;
        ground_height = candidate_ground_height;

        return true;
    }

    //平面残差Gaussian
    void TerrainAnalyzer::computeResidualStatistics(
        const std::vector<Eigen::Vector3d> & points,
        const Eigen::Vector3d & centroid,
        const Eigen::Vector3d & normal,
        double & mean,
        double & stddev,
        double & outlier_ratio
    )
    {
        mean = 0.0;
        stddev = 0.0;
        outlier_ratio = 0.0;

        if (points.empty()){
            return;
        }

        std::vector<double> residuals;
        residuals.reserve(points.size());

        for (const auto & point : points){
            const double residual = normal.dot(point - centroid);

            residuals.push_back(residual);
            mean += residual;
        }

        mean /= static_cast<double>(residuals.size());
        double variance = 0.0;

        for (const double residual : residuals){
            const double diff = residual - mean;

            variance += diff * diff;
        }

        variance /= static_cast<double>(residuals.size());
        stddev = std::sqrt(variance);

        if (stddev > 1e-12){
            const double threshold = 3.0 * stddev;
            std::size_t outliers = 0;

            for (const double residual : residuals){
                if (std::abs(residual - mean) > threshold){
                    ++outliers;
                }
            }
            outlier_ratio = static_cast<double>(outliers) / static_cast<double>(residuals.size());
        }
    }


}    //namespace terrain_analyzer