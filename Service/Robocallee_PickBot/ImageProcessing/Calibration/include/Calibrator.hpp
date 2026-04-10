#pragma once

#include "Integrated.hpp"
#include "opencv2/opencv.hpp"

#define ERROR -1;

namespace Calib
{
	using vvp3f = Integrated::vvec<cv::Point3f>;
	using vvp3d = Integrated::vvec<cv::Point3d>;

	using vvp2f = Integrated::vvec<cv::Point2f>;
	using vvp2d = Integrated::vvec<cv::Point2d>;

	using vp3f = Integrated::vec<cv::Point3f>;
	using vp3d = Integrated::vec<cv::Point3d>;

	using vp2f = Integrated::vec<cv::Point2f>;
	using vp2d = Integrated::vec<cv::Point2d>;

	using vMat = Integrated::vec<cv::Mat>;

	class Calibrator
	{
	private:
		cv::Mat					cameraMatrix_;
		cv::Mat					distCoeffs_;
		cv::Mat					rvec_;
		cv::Mat					tvec_;
		cv::Mat					cam2gripper_;
		
	public:
		using s_ptr = std::shared_ptr<Calibrator>;

		Calibrator();
		Calibrator(const std::string filePath);
		~Calibrator();

		const cv::Mat GetCameraMatrix() const { return cameraMatrix_; }
		const cv::Mat GetdistCoeffs() const { return distCoeffs_; }
		const cv::Mat Getcam2gripper() const { return cam2gripper_; }

		double CameraCalibration(
			vMat& imgs,
			const cv::Size board,
			const float resolution,
			const bool subpix = true
		);

		double MultiCameraCalibration(
			vvp3f& objectPoints,
			vvp2f& imagePoints,
			cv::Mat& cameraMatrix,
			cv::Mat& distCoeffs,
            cv::Size size
		);

		double CameraCalibration(
			vp3f& objectPoints,
			vp2f& imagePoints,
			cv::Mat& cameraMatrix,
			cv::Mat& distCoeffs,
            cv::Size size
		);

		bool GetMultiChessboardPoints(
            vMat& imgs,
            vvp3f& objectPoints,
            vvp2f& imagePoints,
            const cv::Size board,
            const float resolution,
            const bool subpix = true
        );

		bool GetChessboardPoints(
			cv::Mat& imgs,
			vp3f& objectPoints,
			vp2f& imagePoints,
			const cv::Size board,
			const float resolution,
			const bool subpix = true
		);

		double ReprojectionError(
			const vp3f& objectPoints,
    		const vp2f& imagePoints,
    		const cv::Mat& rvec,
    		const cv::Mat& tvec,
    		const cv::Mat& cameraMatrix,
    		const cv::Mat& distCoeffs
		);

		bool saveCameraParams(const std::string& filename);

		bool loadCameraParams(const std::string& filename);

		bool HomogeneousTransform(cv::Point point2d , cv::Point3d point3d);

		bool MultisolvePnP(
			const vvp3f& objects,
			const vvp2f& images,
			const cv::Mat& cameraMatrix,
			const cv::Mat& distCoeffs,
			vMat& rvecs,
			vMat& tvecs
		);

		bool solvePnP(
			const vp3f& objects,
			const vp2f& images,
			const cv::Mat& cameraMatrix,
			const cv::Mat& distCoeffs,
			cv::Mat& rvec,
			cv::Mat& tvec
		);

		bool TransformCameraPose(
            std::vector<cv::Point>& 		point2d, // mm
            std::vector<cv::Point3d>& 		point3d, // mm
            const cv::Mat& 					cameraMatrix,
            const cv::Mat& 					distCoeffs,
            const double 					depth,
            const bool 						useUnDist = false
        );
	};
};