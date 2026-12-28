/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef ORBEXTRACTOR_H
#define ORBEXTRACTOR_H

#include <vector>
#include <list>
#include <opencv2/opencv.hpp>


namespace ORB_SLAM3
{

// ---- LINE CORNERS (project addition) ----
// Plain doors / walls / floor tiles have almost no ORB corners but clear straight EDGES.
// We find line segments (LSD), intersect pairs of lines, and add the crossing points (inside the picture)
// as EXTRA keypoints at pyramid level 0. ORB-SLAM then gives them normal ORB descriptors and uses them
// like any other point (tracking, mapping). The map stays a point cloud.
// ON/OFF without rebuilding:  set the environment variable ORB_LINE_CORNERS=0 to switch it OFF
// (PowerShell:  $env:ORB_LINE_CORNERS="0"  before starting the SLAM program). Default = ON.
bool LineCornersEnabled();
int  LineCornersLastFrame();     // how many line corners were added in the last picture
int  LineSegmentsLastFrame();    // how many line segments were found in the last picture
// Each added keypoint has class_id = LINE_CORNER_ID (normal ORB keypoints keep class_id = -1)
const int LINE_CORNER_ID = 7777;
// ---- corners OUTSIDE the picture (the supervisor's full idea) ----
// A crossing of two lines that lies OUTSIDE the picture (up to LINE_VIRTUAL_MARGIN x picture size away)
// is added too: its coordinates are outside the image, and its descriptor (32 bytes, like ORB) is built
// from the two lines (angle between them, corner direction, brightness on both sides of each line).
// These keypoints have class_id = LINE_VIRTUAL_ID. Frame.cc widens its search area by the same margin.
// Switch only these off:  set ORB_LINE_VIRTUAL=0   (PowerShell:  $env:ORB_LINE_VIRTUAL="0")
const int   LINE_VIRTUAL_ID = 7778;
const float LINE_VIRTUAL_MARGIN = 0.5f;
const int   LINE_VIRTUAL_OCTAVE = 3;    // pyramid level given to outside corners (sigma 1.7 px, wider search)
bool LineVirtualEnabled();
int  LineVirtualLastFrame();     // how many outside corners were added in the last picture

class ExtractorNode
{
public:
    ExtractorNode():bNoMore(false){}

    void DivideNode(ExtractorNode &n1, ExtractorNode &n2, ExtractorNode &n3, ExtractorNode &n4);

    std::vector<cv::KeyPoint> vKeys;
    cv::Point2i UL, UR, BL, BR;
    std::list<ExtractorNode>::iterator lit;
    bool bNoMore;
};

class ORBextractor
{
public:
    
    enum {HARRIS_SCORE=0, FAST_SCORE=1 };

    ORBextractor(int nfeatures, float scaleFactor, int nlevels,
                 int iniThFAST, int minThFAST);

    ~ORBextractor(){}

    // Compute the ORB features and descriptors on an image.
    // ORB are dispersed on the image using an octree.
    // Mask is ignored in the current implementation.
    int operator()( cv::InputArray _image, cv::InputArray _mask,
                    std::vector<cv::KeyPoint>& _keypoints,
                    cv::OutputArray _descriptors, std::vector<int> &vLappingArea);

    int inline GetLevels(){
        return nlevels;}

    float inline GetScaleFactor(){
        return scaleFactor;}

    std::vector<float> inline GetScaleFactors(){
        return mvScaleFactor;
    }

    std::vector<float> inline GetInverseScaleFactors(){
        return mvInvScaleFactor;
    }

    std::vector<float> inline GetScaleSigmaSquares(){
        return mvLevelSigma2;
    }

    std::vector<float> inline GetInverseScaleSigmaSquares(){
        return mvInvLevelSigma2;
    }

    std::vector<cv::Mat> mvImagePyramid;

protected:

    void ComputePyramid(cv::Mat image);
    void ComputeKeyPointsOctTree(std::vector<std::vector<cv::KeyPoint> >& allKeypoints);    
    std::vector<cv::KeyPoint> DistributeOctTree(const std::vector<cv::KeyPoint>& vToDistributeKeys, const int &minX,
                                           const int &maxX, const int &minY, const int &maxY, const int &nFeatures, const int &level);

    void ComputeKeyPointsOld(std::vector<std::vector<cv::KeyPoint> >& allKeypoints);
    void AddLineCorners(std::vector<cv::KeyPoint>& level0Keys);   // LINE CORNERS (project addition)
    std::vector<cv::KeyPoint> mvVirtualKeys;                      // LINE CORNERS outside the picture
    cv::Mat mVirtualDesc;                                         // their descriptors (one row each)
    std::vector<cv::Point> pattern;

    int nfeatures;
    double scaleFactor;
    int nlevels;
    int iniThFAST;
    int minThFAST;

    std::vector<int> mnFeaturesPerLevel;

    std::vector<int> umax;

    std::vector<float> mvScaleFactor;
    std::vector<float> mvInvScaleFactor;    
    std::vector<float> mvLevelSigma2;
    std::vector<float> mvInvLevelSigma2;
};

} //namespace ORB_SLAM

#endif

