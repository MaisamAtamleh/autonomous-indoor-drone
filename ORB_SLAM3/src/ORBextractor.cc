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

/**
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*
*/


#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <vector>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <sstream>
#include <string>

#include "ORBextractor.h"


using namespace cv;
using namespace std;

namespace ORB_SLAM3
{

    const int PATCH_SIZE = 31;
    const int HALF_PATCH_SIZE = 15;
    const int EDGE_THRESHOLD = 19;


    static float IC_Angle(const Mat& image, Point2f pt,  const vector<int> & u_max)
    {
        int m_01 = 0, m_10 = 0;

        const uchar* center = &image.at<uchar> (cvRound(pt.y), cvRound(pt.x));

        // Treat the center line differently, v=0
        for (int u = -HALF_PATCH_SIZE; u <= HALF_PATCH_SIZE; ++u)
            m_10 += u * center[u];

        // Go line by line in the circuI853lar patch
        int step = (int)image.step1();
        for (int v = 1; v <= HALF_PATCH_SIZE; ++v)
        {
            // Proceed over the two lines
            int v_sum = 0;
            int d = u_max[v];
            for (int u = -d; u <= d; ++u)
            {
                int val_plus = center[u + v*step], val_minus = center[u - v*step];
                v_sum += (val_plus - val_minus);
                m_10 += u * (val_plus + val_minus);
            }
            m_01 += v * v_sum;
        }

        return fastAtan2((float)m_01, (float)m_10);
    }


    const float factorPI = (float)(CV_PI/180.f);
    static void computeOrbDescriptor(const KeyPoint& kpt,
                                     const Mat& img, const Point* pattern,
                                     uchar* desc)
    {
        float angle = (float)kpt.angle*factorPI;
        float a = (float)cos(angle), b = (float)sin(angle);

        const uchar* center = &img.at<uchar>(cvRound(kpt.pt.y), cvRound(kpt.pt.x));
        const int step = (int)img.step;

#define GET_VALUE(idx) \
        center[cvRound(pattern[idx].x*b + pattern[idx].y*a)*step + \
               cvRound(pattern[idx].x*a - pattern[idx].y*b)]


        for (int i = 0; i < 32; ++i, pattern += 16)
        {
            int t0, t1, val;
            t0 = GET_VALUE(0); t1 = GET_VALUE(1);
            val = t0 < t1;
            t0 = GET_VALUE(2); t1 = GET_VALUE(3);
            val |= (t0 < t1) << 1;
            t0 = GET_VALUE(4); t1 = GET_VALUE(5);
            val |= (t0 < t1) << 2;
            t0 = GET_VALUE(6); t1 = GET_VALUE(7);
            val |= (t0 < t1) << 3;
            t0 = GET_VALUE(8); t1 = GET_VALUE(9);
            val |= (t0 < t1) << 4;
            t0 = GET_VALUE(10); t1 = GET_VALUE(11);
            val |= (t0 < t1) << 5;
            t0 = GET_VALUE(12); t1 = GET_VALUE(13);
            val |= (t0 < t1) << 6;
            t0 = GET_VALUE(14); t1 = GET_VALUE(15);
            val |= (t0 < t1) << 7;

            desc[i] = (uchar)val;
        }

#undef GET_VALUE
    }


    static int bit_pattern_31_[256*4] =
            {
                    8,-3, 9,5/*mean (0), correlation (0)*/,
                    4,2, 7,-12/*mean (1.12461e-05), correlation (0.0437584)*/,
                    -11,9, -8,2/*mean (3.37382e-05), correlation (0.0617409)*/,
                    7,-12, 12,-13/*mean (5.62303e-05), correlation (0.0636977)*/,
                    2,-13, 2,12/*mean (0.000134953), correlation (0.085099)*/,
                    1,-7, 1,6/*mean (0.000528565), correlation (0.0857175)*/,
                    -2,-10, -2,-4/*mean (0.0188821), correlation (0.0985774)*/,
                    -13,-13, -11,-8/*mean (0.0363135), correlation (0.0899616)*/,
                    -13,-3, -12,-9/*mean (0.121806), correlation (0.099849)*/,
                    10,4, 11,9/*mean (0.122065), correlation (0.093285)*/,
                    -13,-8, -8,-9/*mean (0.162787), correlation (0.0942748)*/,
                    -11,7, -9,12/*mean (0.21561), correlation (0.0974438)*/,
                    7,7, 12,6/*mean (0.160583), correlation (0.130064)*/,
                    -4,-5, -3,0/*mean (0.228171), correlation (0.132998)*/,
                    -13,2, -12,-3/*mean (0.00997526), correlation (0.145926)*/,
                    -9,0, -7,5/*mean (0.198234), correlation (0.143636)*/,
                    12,-6, 12,-1/*mean (0.0676226), correlation (0.16689)*/,
                    -3,6, -2,12/*mean (0.166847), correlation (0.171682)*/,
                    -6,-13, -4,-8/*mean (0.101215), correlation (0.179716)*/,
                    11,-13, 12,-8/*mean (0.200641), correlation (0.192279)*/,
                    4,7, 5,1/*mean (0.205106), correlation (0.186848)*/,
                    5,-3, 10,-3/*mean (0.234908), correlation (0.192319)*/,
                    3,-7, 6,12/*mean (0.0709964), correlation (0.210872)*/,
                    -8,-7, -6,-2/*mean (0.0939834), correlation (0.212589)*/,
                    -2,11, -1,-10/*mean (0.127778), correlation (0.20866)*/,
                    -13,12, -8,10/*mean (0.14783), correlation (0.206356)*/,
                    -7,3, -5,-3/*mean (0.182141), correlation (0.198942)*/,
                    -4,2, -3,7/*mean (0.188237), correlation (0.21384)*/,
                    -10,-12, -6,11/*mean (0.14865), correlation (0.23571)*/,
                    5,-12, 6,-7/*mean (0.222312), correlation (0.23324)*/,
                    5,-6, 7,-1/*mean (0.229082), correlation (0.23389)*/,
                    1,0, 4,-5/*mean (0.241577), correlation (0.215286)*/,
                    9,11, 11,-13/*mean (0.00338507), correlation (0.251373)*/,
                    4,7, 4,12/*mean (0.131005), correlation (0.257622)*/,
                    2,-1, 4,4/*mean (0.152755), correlation (0.255205)*/,
                    -4,-12, -2,7/*mean (0.182771), correlation (0.244867)*/,
                    -8,-5, -7,-10/*mean (0.186898), correlation (0.23901)*/,
                    4,11, 9,12/*mean (0.226226), correlation (0.258255)*/,
                    0,-8, 1,-13/*mean (0.0897886), correlation (0.274827)*/,
                    -13,-2, -8,2/*mean (0.148774), correlation (0.28065)*/,
                    -3,-2, -2,3/*mean (0.153048), correlation (0.283063)*/,
                    -6,9, -4,-9/*mean (0.169523), correlation (0.278248)*/,
                    8,12, 10,7/*mean (0.225337), correlation (0.282851)*/,
                    0,9, 1,3/*mean (0.226687), correlation (0.278734)*/,
                    7,-5, 11,-10/*mean (0.00693882), correlation (0.305161)*/,
                    -13,-6, -11,0/*mean (0.0227283), correlation (0.300181)*/,
                    10,7, 12,1/*mean (0.125517), correlation (0.31089)*/,
                    -6,-3, -6,12/*mean (0.131748), correlation (0.312779)*/,
                    10,-9, 12,-4/*mean (0.144827), correlation (0.292797)*/,
                    -13,8, -8,-12/*mean (0.149202), correlation (0.308918)*/,
                    -13,0, -8,-4/*mean (0.160909), correlation (0.310013)*/,
                    3,3, 7,8/*mean (0.177755), correlation (0.309394)*/,
                    5,7, 10,-7/*mean (0.212337), correlation (0.310315)*/,
                    -1,7, 1,-12/*mean (0.214429), correlation (0.311933)*/,
                    3,-10, 5,6/*mean (0.235807), correlation (0.313104)*/,
                    2,-4, 3,-10/*mean (0.00494827), correlation (0.344948)*/,
                    -13,0, -13,5/*mean (0.0549145), correlation (0.344675)*/,
                    -13,-7, -12,12/*mean (0.103385), correlation (0.342715)*/,
                    -13,3, -11,8/*mean (0.134222), correlation (0.322922)*/,
                    -7,12, -4,7/*mean (0.153284), correlation (0.337061)*/,
                    6,-10, 12,8/*mean (0.154881), correlation (0.329257)*/,
                    -9,-1, -7,-6/*mean (0.200967), correlation (0.33312)*/,
                    -2,-5, 0,12/*mean (0.201518), correlation (0.340635)*/,
                    -12,5, -7,5/*mean (0.207805), correlation (0.335631)*/,
                    3,-10, 8,-13/*mean (0.224438), correlation (0.34504)*/,
                    -7,-7, -4,5/*mean (0.239361), correlation (0.338053)*/,
                    -3,-2, -1,-7/*mean (0.240744), correlation (0.344322)*/,
                    2,9, 5,-11/*mean (0.242949), correlation (0.34145)*/,
                    -11,-13, -5,-13/*mean (0.244028), correlation (0.336861)*/,
                    -1,6, 0,-1/*mean (0.247571), correlation (0.343684)*/,
                    5,-3, 5,2/*mean (0.000697256), correlation (0.357265)*/,
                    -4,-13, -4,12/*mean (0.00213675), correlation (0.373827)*/,
                    -9,-6, -9,6/*mean (0.0126856), correlation (0.373938)*/,
                    -12,-10, -8,-4/*mean (0.0152497), correlation (0.364237)*/,
                    10,2, 12,-3/*mean (0.0299933), correlation (0.345292)*/,
                    7,12, 12,12/*mean (0.0307242), correlation (0.366299)*/,
                    -7,-13, -6,5/*mean (0.0534975), correlation (0.368357)*/,
                    -4,9, -3,4/*mean (0.099865), correlation (0.372276)*/,
                    7,-1, 12,2/*mean (0.117083), correlation (0.364529)*/,
                    -7,6, -5,1/*mean (0.126125), correlation (0.369606)*/,
                    -13,11, -12,5/*mean (0.130364), correlation (0.358502)*/,
                    -3,7, -2,-6/*mean (0.131691), correlation (0.375531)*/,
                    7,-8, 12,-7/*mean (0.160166), correlation (0.379508)*/,
                    -13,-7, -11,-12/*mean (0.167848), correlation (0.353343)*/,
                    1,-3, 12,12/*mean (0.183378), correlation (0.371916)*/,
                    2,-6, 3,0/*mean (0.228711), correlation (0.371761)*/,
                    -4,3, -2,-13/*mean (0.247211), correlation (0.364063)*/,
                    -1,-13, 1,9/*mean (0.249325), correlation (0.378139)*/,
                    7,1, 8,-6/*mean (0.000652272), correlation (0.411682)*/,
                    1,-1, 3,12/*mean (0.00248538), correlation (0.392988)*/,
                    9,1, 12,6/*mean (0.0206815), correlation (0.386106)*/,
                    -1,-9, -1,3/*mean (0.0364485), correlation (0.410752)*/,
                    -13,-13, -10,5/*mean (0.0376068), correlation (0.398374)*/,
                    7,7, 10,12/*mean (0.0424202), correlation (0.405663)*/,
                    12,-5, 12,9/*mean (0.0942645), correlation (0.410422)*/,
                    6,3, 7,11/*mean (0.1074), correlation (0.413224)*/,
                    5,-13, 6,10/*mean (0.109256), correlation (0.408646)*/,
                    2,-12, 2,3/*mean (0.131691), correlation (0.416076)*/,
                    3,8, 4,-6/*mean (0.165081), correlation (0.417569)*/,
                    2,6, 12,-13/*mean (0.171874), correlation (0.408471)*/,
                    9,-12, 10,3/*mean (0.175146), correlation (0.41296)*/,
                    -8,4, -7,9/*mean (0.183682), correlation (0.402956)*/,
                    -11,12, -4,-6/*mean (0.184672), correlation (0.416125)*/,
                    1,12, 2,-8/*mean (0.191487), correlation (0.386696)*/,
                    6,-9, 7,-4/*mean (0.192668), correlation (0.394771)*/,
                    2,3, 3,-2/*mean (0.200157), correlation (0.408303)*/,
                    6,3, 11,0/*mean (0.204588), correlation (0.411762)*/,
                    3,-3, 8,-8/*mean (0.205904), correlation (0.416294)*/,
                    7,8, 9,3/*mean (0.213237), correlation (0.409306)*/,
                    -11,-5, -6,-4/*mean (0.243444), correlation (0.395069)*/,
                    -10,11, -5,10/*mean (0.247672), correlation (0.413392)*/,
                    -5,-8, -3,12/*mean (0.24774), correlation (0.411416)*/,
                    -10,5, -9,0/*mean (0.00213675), correlation (0.454003)*/,
                    8,-1, 12,-6/*mean (0.0293635), correlation (0.455368)*/,
                    4,-6, 6,-11/*mean (0.0404971), correlation (0.457393)*/,
                    -10,12, -8,7/*mean (0.0481107), correlation (0.448364)*/,
                    4,-2, 6,7/*mean (0.050641), correlation (0.455019)*/,
                    -2,0, -2,12/*mean (0.0525978), correlation (0.44338)*/,
                    -5,-8, -5,2/*mean (0.0629667), correlation (0.457096)*/,
                    7,-6, 10,12/*mean (0.0653846), correlation (0.445623)*/,
                    -9,-13, -8,-8/*mean (0.0858749), correlation (0.449789)*/,
                    -5,-13, -5,-2/*mean (0.122402), correlation (0.450201)*/,
                    8,-8, 9,-13/*mean (0.125416), correlation (0.453224)*/,
                    -9,-11, -9,0/*mean (0.130128), correlation (0.458724)*/,
                    1,-8, 1,-2/*mean (0.132467), correlation (0.440133)*/,
                    7,-4, 9,1/*mean (0.132692), correlation (0.454)*/,
                    -2,1, -1,-4/*mean (0.135695), correlation (0.455739)*/,
                    11,-6, 12,-11/*mean (0.142904), correlation (0.446114)*/,
                    -12,-9, -6,4/*mean (0.146165), correlation (0.451473)*/,
                    3,7, 7,12/*mean (0.147627), correlation (0.456643)*/,
                    5,5, 10,8/*mean (0.152901), correlation (0.455036)*/,
                    0,-4, 2,8/*mean (0.167083), correlation (0.459315)*/,
                    -9,12, -5,-13/*mean (0.173234), correlation (0.454706)*/,
                    0,7, 2,12/*mean (0.18312), correlation (0.433855)*/,
                    -1,2, 1,7/*mean (0.185504), correlation (0.443838)*/,
                    5,11, 7,-9/*mean (0.185706), correlation (0.451123)*/,
                    3,5, 6,-8/*mean (0.188968), correlation (0.455808)*/,
                    -13,-4, -8,9/*mean (0.191667), correlation (0.459128)*/,
                    -5,9, -3,-3/*mean (0.193196), correlation (0.458364)*/,
                    -4,-7, -3,-12/*mean (0.196536), correlation (0.455782)*/,
                    6,5, 8,0/*mean (0.1972), correlation (0.450481)*/,
                    -7,6, -6,12/*mean (0.199438), correlation (0.458156)*/,
                    -13,6, -5,-2/*mean (0.211224), correlation (0.449548)*/,
                    1,-10, 3,10/*mean (0.211718), correlation (0.440606)*/,
                    4,1, 8,-4/*mean (0.213034), correlation (0.443177)*/,
                    -2,-2, 2,-13/*mean (0.234334), correlation (0.455304)*/,
                    2,-12, 12,12/*mean (0.235684), correlation (0.443436)*/,
                    -2,-13, 0,-6/*mean (0.237674), correlation (0.452525)*/,
                    4,1, 9,3/*mean (0.23962), correlation (0.444824)*/,
                    -6,-10, -3,-5/*mean (0.248459), correlation (0.439621)*/,
                    -3,-13, -1,1/*mean (0.249505), correlation (0.456666)*/,
                    7,5, 12,-11/*mean (0.00119208), correlation (0.495466)*/,
                    4,-2, 5,-7/*mean (0.00372245), correlation (0.484214)*/,
                    -13,9, -9,-5/*mean (0.00741116), correlation (0.499854)*/,
                    7,1, 8,6/*mean (0.0208952), correlation (0.499773)*/,
                    7,-8, 7,6/*mean (0.0220085), correlation (0.501609)*/,
                    -7,-4, -7,1/*mean (0.0233806), correlation (0.496568)*/,
                    -8,11, -7,-8/*mean (0.0236505), correlation (0.489719)*/,
                    -13,6, -12,-8/*mean (0.0268781), correlation (0.503487)*/,
                    2,4, 3,9/*mean (0.0323324), correlation (0.501938)*/,
                    10,-5, 12,3/*mean (0.0399235), correlation (0.494029)*/,
                    -6,-5, -6,7/*mean (0.0420153), correlation (0.486579)*/,
                    8,-3, 9,-8/*mean (0.0548021), correlation (0.484237)*/,
                    2,-12, 2,8/*mean (0.0616622), correlation (0.496642)*/,
                    -11,-2, -10,3/*mean (0.0627755), correlation (0.498563)*/,
                    -12,-13, -7,-9/*mean (0.0829622), correlation (0.495491)*/,
                    -11,0, -10,-5/*mean (0.0843342), correlation (0.487146)*/,
                    5,-3, 11,8/*mean (0.0929937), correlation (0.502315)*/,
                    -2,-13, -1,12/*mean (0.113327), correlation (0.48941)*/,
                    -1,-8, 0,9/*mean (0.132119), correlation (0.467268)*/,
                    -13,-11, -12,-5/*mean (0.136269), correlation (0.498771)*/,
                    -10,-2, -10,11/*mean (0.142173), correlation (0.498714)*/,
                    -3,9, -2,-13/*mean (0.144141), correlation (0.491973)*/,
                    2,-3, 3,2/*mean (0.14892), correlation (0.500782)*/,
                    -9,-13, -4,0/*mean (0.150371), correlation (0.498211)*/,
                    -4,6, -3,-10/*mean (0.152159), correlation (0.495547)*/,
                    -4,12, -2,-7/*mean (0.156152), correlation (0.496925)*/,
                    -6,-11, -4,9/*mean (0.15749), correlation (0.499222)*/,
                    6,-3, 6,11/*mean (0.159211), correlation (0.503821)*/,
                    -13,11, -5,5/*mean (0.162427), correlation (0.501907)*/,
                    11,11, 12,6/*mean (0.16652), correlation (0.497632)*/,
                    7,-5, 12,-2/*mean (0.169141), correlation (0.484474)*/,
                    -1,12, 0,7/*mean (0.169456), correlation (0.495339)*/,
                    -4,-8, -3,-2/*mean (0.171457), correlation (0.487251)*/,
                    -7,1, -6,7/*mean (0.175), correlation (0.500024)*/,
                    -13,-12, -8,-13/*mean (0.175866), correlation (0.497523)*/,
                    -7,-2, -6,-8/*mean (0.178273), correlation (0.501854)*/,
                    -8,5, -6,-9/*mean (0.181107), correlation (0.494888)*/,
                    -5,-1, -4,5/*mean (0.190227), correlation (0.482557)*/,
                    -13,7, -8,10/*mean (0.196739), correlation (0.496503)*/,
                    1,5, 5,-13/*mean (0.19973), correlation (0.499759)*/,
                    1,0, 10,-13/*mean (0.204465), correlation (0.49873)*/,
                    9,12, 10,-1/*mean (0.209334), correlation (0.49063)*/,
                    5,-8, 10,-9/*mean (0.211134), correlation (0.503011)*/,
                    -1,11, 1,-13/*mean (0.212), correlation (0.499414)*/,
                    -9,-3, -6,2/*mean (0.212168), correlation (0.480739)*/,
                    -1,-10, 1,12/*mean (0.212731), correlation (0.502523)*/,
                    -13,1, -8,-10/*mean (0.21327), correlation (0.489786)*/,
                    8,-11, 10,-6/*mean (0.214159), correlation (0.488246)*/,
                    2,-13, 3,-6/*mean (0.216993), correlation (0.50287)*/,
                    7,-13, 12,-9/*mean (0.223639), correlation (0.470502)*/,
                    -10,-10, -5,-7/*mean (0.224089), correlation (0.500852)*/,
                    -10,-8, -8,-13/*mean (0.228666), correlation (0.502629)*/,
                    4,-6, 8,5/*mean (0.22906), correlation (0.498305)*/,
                    3,12, 8,-13/*mean (0.233378), correlation (0.503825)*/,
                    -4,2, -3,-3/*mean (0.234323), correlation (0.476692)*/,
                    5,-13, 10,-12/*mean (0.236392), correlation (0.475462)*/,
                    4,-13, 5,-1/*mean (0.236842), correlation (0.504132)*/,
                    -9,9, -4,3/*mean (0.236977), correlation (0.497739)*/,
                    0,3, 3,-9/*mean (0.24314), correlation (0.499398)*/,
                    -12,1, -6,1/*mean (0.243297), correlation (0.489447)*/,
                    3,2, 4,-8/*mean (0.00155196), correlation (0.553496)*/,
                    -10,-10, -10,9/*mean (0.00239541), correlation (0.54297)*/,
                    8,-13, 12,12/*mean (0.0034413), correlation (0.544361)*/,
                    -8,-12, -6,-5/*mean (0.003565), correlation (0.551225)*/,
                    2,2, 3,7/*mean (0.00835583), correlation (0.55285)*/,
                    10,6, 11,-8/*mean (0.00885065), correlation (0.540913)*/,
                    6,8, 8,-12/*mean (0.0101552), correlation (0.551085)*/,
                    -7,10, -6,5/*mean (0.0102227), correlation (0.533635)*/,
                    -3,-9, -3,9/*mean (0.0110211), correlation (0.543121)*/,
                    -1,-13, -1,5/*mean (0.0113473), correlation (0.550173)*/,
                    -3,-7, -3,4/*mean (0.0140913), correlation (0.554774)*/,
                    -8,-2, -8,3/*mean (0.017049), correlation (0.55461)*/,
                    4,2, 12,12/*mean (0.01778), correlation (0.546921)*/,
                    2,-5, 3,11/*mean (0.0224022), correlation (0.549667)*/,
                    6,-9, 11,-13/*mean (0.029161), correlation (0.546295)*/,
                    3,-1, 7,12/*mean (0.0303081), correlation (0.548599)*/,
                    11,-1, 12,4/*mean (0.0355151), correlation (0.523943)*/,
                    -3,0, -3,6/*mean (0.0417904), correlation (0.543395)*/,
                    4,-11, 4,12/*mean (0.0487292), correlation (0.542818)*/,
                    2,-4, 2,1/*mean (0.0575124), correlation (0.554888)*/,
                    -10,-6, -8,1/*mean (0.0594242), correlation (0.544026)*/,
                    -13,7, -11,1/*mean (0.0597391), correlation (0.550524)*/,
                    -13,12, -11,-13/*mean (0.0608974), correlation (0.55383)*/,
                    6,0, 11,-13/*mean (0.065126), correlation (0.552006)*/,
                    0,-1, 1,4/*mean (0.074224), correlation (0.546372)*/,
                    -13,3, -9,-2/*mean (0.0808592), correlation (0.554875)*/,
                    -9,8, -6,-3/*mean (0.0883378), correlation (0.551178)*/,
                    -13,-6, -8,-2/*mean (0.0901035), correlation (0.548446)*/,
                    5,-9, 8,10/*mean (0.0949843), correlation (0.554694)*/,
                    2,7, 3,-9/*mean (0.0994152), correlation (0.550979)*/,
                    -1,-6, -1,-1/*mean (0.10045), correlation (0.552714)*/,
                    9,5, 11,-2/*mean (0.100686), correlation (0.552594)*/,
                    11,-3, 12,-8/*mean (0.101091), correlation (0.532394)*/,
                    3,0, 3,5/*mean (0.101147), correlation (0.525576)*/,
                    -1,4, 0,10/*mean (0.105263), correlation (0.531498)*/,
                    3,-6, 4,5/*mean (0.110785), correlation (0.540491)*/,
                    -13,0, -10,5/*mean (0.112798), correlation (0.536582)*/,
                    5,8, 12,11/*mean (0.114181), correlation (0.555793)*/,
                    8,9, 9,-6/*mean (0.117431), correlation (0.553763)*/,
                    7,-4, 8,-12/*mean (0.118522), correlation (0.553452)*/,
                    -10,4, -10,9/*mean (0.12094), correlation (0.554785)*/,
                    7,3, 12,4/*mean (0.122582), correlation (0.555825)*/,
                    9,-7, 10,-2/*mean (0.124978), correlation (0.549846)*/,
                    7,0, 12,-2/*mean (0.127002), correlation (0.537452)*/,
                    -1,-6, 0,-11/*mean (0.127148), correlation (0.547401)*/
            };

    ORBextractor::ORBextractor(int _nfeatures, float _scaleFactor, int _nlevels,
                               int _iniThFAST, int _minThFAST):
            nfeatures(_nfeatures), scaleFactor(_scaleFactor), nlevels(_nlevels),
            iniThFAST(_iniThFAST), minThFAST(_minThFAST)
    {
        mvScaleFactor.resize(nlevels);
        mvLevelSigma2.resize(nlevels);
        mvScaleFactor[0]=1.0f;
        mvLevelSigma2[0]=1.0f;
        for(int i=1; i<nlevels; i++)
        {
            mvScaleFactor[i]=mvScaleFactor[i-1]*scaleFactor;
            mvLevelSigma2[i]=mvScaleFactor[i]*mvScaleFactor[i];
        }

        mvInvScaleFactor.resize(nlevels);
        mvInvLevelSigma2.resize(nlevels);
        for(int i=0; i<nlevels; i++)
        {
            mvInvScaleFactor[i]=1.0f/mvScaleFactor[i];
            mvInvLevelSigma2[i]=1.0f/mvLevelSigma2[i];
        }

        mvImagePyramid.resize(nlevels);

        mnFeaturesPerLevel.resize(nlevels);
        float factor = 1.0f / scaleFactor;
        float nDesiredFeaturesPerScale = nfeatures*(1 - factor)/(1 - (float)pow((double)factor, (double)nlevels));

        int sumFeatures = 0;
        for( int level = 0; level < nlevels-1; level++ )
        {
            mnFeaturesPerLevel[level] = cvRound(nDesiredFeaturesPerScale);
            sumFeatures += mnFeaturesPerLevel[level];
            nDesiredFeaturesPerScale *= factor;
        }
        mnFeaturesPerLevel[nlevels-1] = std::max(nfeatures - sumFeatures, 0);

        const int npoints = 512;
        const Point* pattern0 = (const Point*)bit_pattern_31_;
        std::copy(pattern0, pattern0 + npoints, std::back_inserter(pattern));

        //This is for orientation
        // pre-compute the end of a row in a circular patch
        umax.resize(HALF_PATCH_SIZE + 1);

        int v, v0, vmax = cvFloor(HALF_PATCH_SIZE * sqrt(2.f) / 2 + 1);
        int vmin = cvCeil(HALF_PATCH_SIZE * sqrt(2.f) / 2);
        const double hp2 = HALF_PATCH_SIZE*HALF_PATCH_SIZE;
        for (v = 0; v <= vmax; ++v)
            umax[v] = cvRound(sqrt(hp2 - v * v));

        // Make sure we are symmetric
        for (v = HALF_PATCH_SIZE, v0 = 0; v >= vmin; --v)
        {
            while (umax[v0] == umax[v0 + 1])
                ++v0;
            umax[v] = v0;
            ++v0;
        }
    }

    static void computeOrientation(const Mat& image, vector<KeyPoint>& keypoints, const vector<int>& umax)
    {
        for (vector<KeyPoint>::iterator keypoint = keypoints.begin(),
                     keypointEnd = keypoints.end(); keypoint != keypointEnd; ++keypoint)
        {
            keypoint->angle = IC_Angle(image, keypoint->pt, umax);
        }
    }

    void ExtractorNode::DivideNode(ExtractorNode &n1, ExtractorNode &n2, ExtractorNode &n3, ExtractorNode &n4)
    {
        const int halfX = ceil(static_cast<float>(UR.x-UL.x)/2);
        const int halfY = ceil(static_cast<float>(BR.y-UL.y)/2);

        //Define boundaries of childs
        n1.UL = UL;
        n1.UR = cv::Point2i(UL.x+halfX,UL.y);
        n1.BL = cv::Point2i(UL.x,UL.y+halfY);
        n1.BR = cv::Point2i(UL.x+halfX,UL.y+halfY);
        n1.vKeys.reserve(vKeys.size());

        n2.UL = n1.UR;
        n2.UR = UR;
        n2.BL = n1.BR;
        n2.BR = cv::Point2i(UR.x,UL.y+halfY);
        n2.vKeys.reserve(vKeys.size());

        n3.UL = n1.BL;
        n3.UR = n1.BR;
        n3.BL = BL;
        n3.BR = cv::Point2i(n1.BR.x,BL.y);
        n3.vKeys.reserve(vKeys.size());

        n4.UL = n3.UR;
        n4.UR = n2.BR;
        n4.BL = n3.BR;
        n4.BR = BR;
        n4.vKeys.reserve(vKeys.size());

        //Associate points to childs
        for(size_t i=0;i<vKeys.size();i++)
        {
            const cv::KeyPoint &kp = vKeys[i];
            if(kp.pt.x<n1.UR.x)
            {
                if(kp.pt.y<n1.BR.y)
                    n1.vKeys.push_back(kp);
                else
                    n3.vKeys.push_back(kp);
            }
            else if(kp.pt.y<n1.BR.y)
                n2.vKeys.push_back(kp);
            else
                n4.vKeys.push_back(kp);
        }

        if(n1.vKeys.size()==1)
            n1.bNoMore = true;
        if(n2.vKeys.size()==1)
            n2.bNoMore = true;
        if(n3.vKeys.size()==1)
            n3.bNoMore = true;
        if(n4.vKeys.size()==1)
            n4.bNoMore = true;

    }

    static bool compareNodes(pair<int,ExtractorNode*>& e1, pair<int,ExtractorNode*>& e2){
        if(e1.first < e2.first){
            return true;
        }
        else if(e1.first > e2.first){
            return false;
        }
        else{
            if(e1.second->UL.x < e2.second->UL.x){
                return true;
            }
            else{
                return false;
            }
        }
    }

    vector<cv::KeyPoint> ORBextractor::DistributeOctTree(const vector<cv::KeyPoint>& vToDistributeKeys, const int &minX,
                                                         const int &maxX, const int &minY, const int &maxY, const int &N, const int &level)
    {
        // Compute how many initial nodes
        const int nIni = round(static_cast<float>(maxX-minX)/(maxY-minY));

        const float hX = static_cast<float>(maxX-minX)/nIni;

        list<ExtractorNode> lNodes;

        vector<ExtractorNode*> vpIniNodes;
        vpIniNodes.resize(nIni);

        for(int i=0; i<nIni; i++)
        {
            ExtractorNode ni;
            ni.UL = cv::Point2i(hX*static_cast<float>(i),0);
            ni.UR = cv::Point2i(hX*static_cast<float>(i+1),0);
            ni.BL = cv::Point2i(ni.UL.x,maxY-minY);
            ni.BR = cv::Point2i(ni.UR.x,maxY-minY);
            ni.vKeys.reserve(vToDistributeKeys.size());

            lNodes.push_back(ni);
            vpIniNodes[i] = &lNodes.back();
        }

        //Associate points to childs
        for(size_t i=0;i<vToDistributeKeys.size();i++)
        {
            const cv::KeyPoint &kp = vToDistributeKeys[i];
            vpIniNodes[kp.pt.x/hX]->vKeys.push_back(kp);
        }

        list<ExtractorNode>::iterator lit = lNodes.begin();

        while(lit!=lNodes.end())
        {
            if(lit->vKeys.size()==1)
            {
                lit->bNoMore=true;
                lit++;
            }
            else if(lit->vKeys.empty())
                lit = lNodes.erase(lit);
            else
                lit++;
        }

        bool bFinish = false;

        int iteration = 0;

        vector<pair<int,ExtractorNode*> > vSizeAndPointerToNode;
        vSizeAndPointerToNode.reserve(lNodes.size()*4);

        while(!bFinish)
        {
            iteration++;

            int prevSize = lNodes.size();

            lit = lNodes.begin();

            int nToExpand = 0;

            vSizeAndPointerToNode.clear();

            while(lit!=lNodes.end())
            {
                if(lit->bNoMore)
                {
                    // If node only contains one point do not subdivide and continue
                    lit++;
                    continue;
                }
                else
                {
                    // If more than one point, subdivide
                    ExtractorNode n1,n2,n3,n4;
                    lit->DivideNode(n1,n2,n3,n4);

                    // Add childs if they contain points
                    if(n1.vKeys.size()>0)
                    {
                        lNodes.push_front(n1);
                        if(n1.vKeys.size()>1)
                        {
                            nToExpand++;
                            vSizeAndPointerToNode.push_back(make_pair(n1.vKeys.size(),&lNodes.front()));
                            lNodes.front().lit = lNodes.begin();
                        }
                    }
                    if(n2.vKeys.size()>0)
                    {
                        lNodes.push_front(n2);
                        if(n2.vKeys.size()>1)
                        {
                            nToExpand++;
                            vSizeAndPointerToNode.push_back(make_pair(n2.vKeys.size(),&lNodes.front()));
                            lNodes.front().lit = lNodes.begin();
                        }
                    }
                    if(n3.vKeys.size()>0)
                    {
                        lNodes.push_front(n3);
                        if(n3.vKeys.size()>1)
                        {
                            nToExpand++;
                            vSizeAndPointerToNode.push_back(make_pair(n3.vKeys.size(),&lNodes.front()));
                            lNodes.front().lit = lNodes.begin();
                        }
                    }
                    if(n4.vKeys.size()>0)
                    {
                        lNodes.push_front(n4);
                        if(n4.vKeys.size()>1)
                        {
                            nToExpand++;
                            vSizeAndPointerToNode.push_back(make_pair(n4.vKeys.size(),&lNodes.front()));
                            lNodes.front().lit = lNodes.begin();
                        }
                    }

                    lit=lNodes.erase(lit);
                    continue;
                }
            }

            // Finish if there are more nodes than required features
            // or all nodes contain just one point
            if((int)lNodes.size()>=N || (int)lNodes.size()==prevSize)
            {
                bFinish = true;
            }
            else if(((int)lNodes.size()+nToExpand*3)>N)
            {

                while(!bFinish)
                {

                    prevSize = lNodes.size();

                    vector<pair<int,ExtractorNode*> > vPrevSizeAndPointerToNode = vSizeAndPointerToNode;
                    vSizeAndPointerToNode.clear();

                    sort(vPrevSizeAndPointerToNode.begin(),vPrevSizeAndPointerToNode.end(),compareNodes);
                    for(int j=vPrevSizeAndPointerToNode.size()-1;j>=0;j--)
                    {
                        ExtractorNode n1,n2,n3,n4;
                        vPrevSizeAndPointerToNode[j].second->DivideNode(n1,n2,n3,n4);

                        // Add childs if they contain points
                        if(n1.vKeys.size()>0)
                        {
                            lNodes.push_front(n1);
                            if(n1.vKeys.size()>1)
                            {
                                vSizeAndPointerToNode.push_back(make_pair(n1.vKeys.size(),&lNodes.front()));
                                lNodes.front().lit = lNodes.begin();
                            }
                        }
                        if(n2.vKeys.size()>0)
                        {
                            lNodes.push_front(n2);
                            if(n2.vKeys.size()>1)
                            {
                                vSizeAndPointerToNode.push_back(make_pair(n2.vKeys.size(),&lNodes.front()));
                                lNodes.front().lit = lNodes.begin();
                            }
                        }
                        if(n3.vKeys.size()>0)
                        {
                            lNodes.push_front(n3);
                            if(n3.vKeys.size()>1)
                            {
                                vSizeAndPointerToNode.push_back(make_pair(n3.vKeys.size(),&lNodes.front()));
                                lNodes.front().lit = lNodes.begin();
                            }
                        }
                        if(n4.vKeys.size()>0)
                        {
                            lNodes.push_front(n4);
                            if(n4.vKeys.size()>1)
                            {
                                vSizeAndPointerToNode.push_back(make_pair(n4.vKeys.size(),&lNodes.front()));
                                lNodes.front().lit = lNodes.begin();
                            }
                        }

                        lNodes.erase(vPrevSizeAndPointerToNode[j].second->lit);

                        if((int)lNodes.size()>=N)
                            break;
                    }

                    if((int)lNodes.size()>=N || (int)lNodes.size()==prevSize)
                        bFinish = true;

                }
            }
        }

        // Retain the best point in each node
        vector<cv::KeyPoint> vResultKeys;
        vResultKeys.reserve(nfeatures);
        for(list<ExtractorNode>::iterator lit=lNodes.begin(); lit!=lNodes.end(); lit++)
        {
            vector<cv::KeyPoint> &vNodeKeys = lit->vKeys;
            cv::KeyPoint* pKP = &vNodeKeys[0];
            float maxResponse = pKP->response;

            for(size_t k=1;k<vNodeKeys.size();k++)
            {
                if(vNodeKeys[k].response>maxResponse)
                {
                    pKP = &vNodeKeys[k];
                    maxResponse = vNodeKeys[k].response;
                }
            }

            vResultKeys.push_back(*pKP);
        }

        return vResultKeys;
    }

    // =====================================================================================
    // LINE CORNERS (project addition) - see ORBextractor.h
    //   inside corners : extra keypoints with a normal ORB descriptor (added before orientation/descriptors)
    //   OUTSIDE corners: extra keypoints with coordinates OUTSIDE the picture and a "line-pair" descriptor
    //                    (built from the two lines that cross there); appended at the end of operator()
    // =====================================================================================
    // =====================================================================================
    // WEAK TEXTURE (project improvement) - $env:ORB_WEAK_TEXTURE="1"
    //   ORB-SLAM3 looks for FAST corners in small cells (~35 px). A cell on a plain wall gives no corner at
    //   iniThFAST (20) and minThFAST (7) -> that part of the picture gets NO points, and facing a white wall
    //   SLAM has nothing left to track. With this switch such an EMPTY cell is searched again with LOWER
    //   thresholds (ORB_WEAK_THS, default "5,3"), so faint real texture (paint, shadows, small marks) still
    //   gives points there. Busy cells are NOT changed. The quadtree afterwards keeps the strongest point per
    //   area, so the point budget moves to the empty areas instead of piling up on furniture.
    //   Not set = exactly as before.
    // =====================================================================================
    static int gLastWeakCells = 0;
    int WeakCellsLastFrame() { return gLastWeakCells; }
    static const std::vector<int>& WeakThresholds()
    {
        static std::vector<int> th;
        static bool init = false;
        if(!init)
        {
            init = true;
            // ON by default with thresholds 3,2 (no PowerShell needed).
            //   ORB_WEAK_TEXTURE=0 -> OFF (original ORB-SLAM3), ORB_WEAK_THS="a,b" -> other thresholds
            const char* on = std::getenv("ORB_WEAK_TEXTURE");
            if(!(on && on[0] == '0'))
            {
                const char* e = std::getenv("ORB_WEAK_THS");
                std::string str = e ? e : "3,2";
                std::stringstream ss(str); std::string tok;
                while(std::getline(ss, tok, ','))
                {
                    const int v = std::atoi(tok.c_str());
                    if(v >= 1 && v < 20) th.push_back(v);
                }
            }
            std::cout << "[WeakTexture] " << (th.empty() ? "OFF" : "ON") << "  extra FAST thresholds for empty cells:";
            for(int v : th) std::cout << " " << v;
            std::cout << "  (default ON; set ORB_WEAK_TEXTURE=0 to switch off)" << std::endl;
        }
        return th;
    }

    static int  gLastLineCorners = 0;
    static int  gLastLineSegments = 0;
    static int  gLastLineVirtual = 0;
    int LineCornersLastFrame()  { return gLastLineCorners; }
    int LineSegmentsLastFrame() { return gLastLineSegments; }
    int LineVirtualLastFrame()  { return gLastLineVirtual; }
    bool LineCornersEnabled()
    {
        static int on = -1;
        if(on < 0)
        {
            const char* e = std::getenv("ORB_LINE_CORNERS");
            on = (e && e[0] == '0') ? 0 : 1;
            std::cout << "[LineCorners] " << (on ? "ON" : "OFF")
                      << "  (set ORB_LINE_CORNERS=0 to switch off)" << std::endl;
            const char* lo = std::getenv("ORB_LC_LOOSE");
            const char* ls = std::getenv("ORB_LSD_SCALE");
            std::cout << "[LineCorners] settings: " << ((lo && lo[0] == '1') ? "LOOSE (ORB_LC_LOOSE=1)" : "normal (as before)")
                      << " | line detector picture size x" << (ls ? ls : "0.5") << std::endl;
        }
        return on == 1;
    }
    // LINE POINTS = besides the crossings, also points ALONG each line (its two ends + every ~40 px).
    //   $env:ORB_LINE_POINTS="1"  (needs line corners ON). Not set = exactly as before (crossings only).
    bool LinePointsEnabled()
    {
        static int on = -1;
        if(on < 0)
        {
            const char* e = std::getenv("ORB_LINE_POINTS");
            on = (LineCornersEnabled() && e && e[0] == '1') ? 1 : 0;
            std::cout << "[LineCorners] points ALONG the lines: " << (on ? "ON" : "OFF")
                      << "  (set ORB_LINE_POINTS=1 to switch on)" << std::endl;
        }
        return on == 1;
    }
    bool LineVirtualEnabled()
    {
        static int on = -1;
        if(on < 0)
        {
            const char* e = std::getenv("ORB_LINE_VIRTUAL");
            on = (LineCornersEnabled() && !(e && e[0] == '0')) ? 1 : 0;
            std::cout << "[LineCorners] corners OUTSIDE the picture: " << (on ? "ON" : "OFF")
                      << "  (set ORB_LINE_VIRTUAL=0 to switch only these off)" << std::endl;
        }
        return on == 1;
    }

    // REAL CORNERS ONLY ("junctions", like Ma et al. 2019).
    //   $env:ORB_LC_JUNCTION="1"  step 1: real corners only, normal ORB descriptor
    //   $env:ORB_LC_JUNCTION="2"  step 2: real corners only + LINE descriptor
    //   $env:ORB_LC_JUNCTION="3"  step 3: ALL inside crossings (L, T, X - as plain ON) + LINE descriptor
    //   (needs line corners ON). Not set = exactly as before.
    //   INSIDE the picture: keep a crossing only if BOTH lines END there (an L corner: door frame corner,
    //     panel corner, wall/ceiling corner). Crossings of lines that only pass each other are dropped
    //     (often lines at different depths = not a fixed 3D point).
    //   Step 2 only: these corners get the LINE descriptor (made from the two lines, like the outside
    //     corners), not the ORB patch (a white patch looks the same everywhere).
    //   OUTSIDE the picture: kept as before.   Line points (ORB_LINE_POINTS / ORB_LP_ENDS): switched off.
    // returns 0 = off, 1 = real corners with the normal ORB descriptor, 2 = real corners with the LINE descriptor
    int LineJunctionMode()
    {
        static int mode = -1;
        if(mode < 0)
        {
            // step 3 by default (no PowerShell needed). ORB_LC_JUNCTION=0 -> off, 1/2/3 -> that step
            const char* e = std::getenv("ORB_LC_JUNCTION");
            mode = (LineCornersEnabled() && !(e && e[0] == '0')) ? 3 : 0;
            if(LineCornersEnabled() && e && e[0] == '1') mode = 1;
            if(LineCornersEnabled() && e && e[0] == '2') mode = 2;
            if(LineCornersEnabled() && e && e[0] == '3') mode = 3;
            std::cout << "[LineCorners] REAL CORNERS ONLY: "
                      << (mode == 0 ? "OFF" : mode == 1 ? "ON - step 1: real corners, normal ORB descriptor (ORB_LC_JUNCTION=1)"
                        : mode == 2 ? "ON - step 2: real corners + LINE descriptor (ORB_LC_JUNCTION=2)"
                                    : "ON - step 3: ALL inside crossings + LINE descriptor (ORB_LC_JUNCTION=3)")
                      << "  (default step 3; set ORB_LC_JUNCTION=0 to switch off)" << std::endl;
            if(mode) std::cout << "[LineCorners]   -> line points along the lines are OFF in this mode" << std::endl;
        }
        return mode;
    }
    bool LineJunctionEnabled() { return LineJunctionMode() > 0; }

    namespace lc
    {
        // switches from PowerShell (no rebuild). Not set = EXACTLY as before.
        //   ORB_LC_LOOSE=1    -> easier line corners (more of them): shorter lines, looser crossing, DUP 10 -> 4 px
        //   ORB_LSD_SCALE=1.0 -> the line detector on the FULL picture (default 0.5 = half size, 4x faster)
        static bool LcLoose()
        {
            const char* e = std::getenv("ORB_LC_LOOSE");
            return e && e[0] == '1';
        }
        // ORB_LC_MORE=1 -> more crossings on long lines (closet doors): up to 8 per line
        //   instead of 3, and (with ORB_LC_JUNCTION=2/3, line descriptor) a crossing is kept even if
        //   an ORB point is near (it has a different descriptor). Not set = exactly as before.
        static bool LcMore()
        {
            static int on = -1;
            if(on < 0)
            {
                const char* e = std::getenv("ORB_LC_MORE");
                on = (e && e[0] == '1') ? 1 : 0;
                std::cout << "[LineCorners] MORE crossings per line (max 8, keep near ORB with line descriptor): "
                          << (on ? "ON" : "OFF") << "  (set ORB_LC_MORE=1 to switch on)" << std::endl;
            }
            return on == 1;
        }
        static float LcLsdScale()
        {
            const char* e = std::getenv("ORB_LSD_SCALE");
            float sc = e ? (float)std::atof(e) : 0.5f;
            return (sc < 0.25f || sc > 1.0f) ? 0.5f : sc;
        }
        // all lengths are in pixels of the FULL picture (level 0)
        const float LSD_SCALE     = LcLsdScale();                 // before: 0.5 (half-size picture, 4x faster)
        const float MIN_SEG_FRAC  = LcLoose() ? 0.015f : 0.03f;   // a segment must be >= 3% of the picture diagonal
        const float MIN_LINE_FRAC = LcLoose() ? 0.04f  : 0.09f;   // after joining pieces: a line >= 9% of the diagonal
        const float MERGE_DEG     = 3.0f;   // pieces with angles closer than this ...
        const float MERGE_PX      = 8.0f;   // ... and this close to the same line = ONE line
        const float MIN_CROSS_DEG = LcLoose() ? 20.0f : 25.0f;    // the two lines must cross at >= 25 deg (not almost parallel)
        const float NEAR_END_PX   = LcLoose() ? 45.0f : 25.0f;    // the crossing must be near BOTH segments (a real L / T / X corner)
        const float DUP_PX        = LcLoose() ? 4.0f  : 10.0f;    // skip a crossing closer than this to an ORB corner already found
        const int   MAX_CORNERS   = 50;     // at most this many line corners per picture (v3: 80 -> 50, faster)
        // Window BLINDS / shutters gave many corners in rows (one frame line x many slats),
        // all looking the same -> SLAM cannot tell them apart and tracks none. A line that crosses many
        // others is a REPEATING pattern: it may give at most MAX_PER_LINE corners.
        const int   MAX_PER_LINE  = LcMore() ? 8 : 3;     // 2 -> 3   (ORB_LC_MORE=1: 8)
        const int   REPEAT_LINE   = 12;     // 5 -> 12 (5 removed almost ALL corners in the flight)
        // ---- corners OUTSIDE the picture (level 3) ----
        const float V_MIN_CROSS_DEG = 30.0f; // outside corners need a clearer crossing (less position error)
        const float V_MIN_LINE_FRAC = 0.10f; // and longer lines (>= 10% of the diagonal)
        const float V_MAX_EXTRAP    = 2.0f;  // corner at most 2 x (line length) beyond the line's visible end
        const float V_MAX_EXTRAP_W  = 0.8f;  // ... and at most 0.8 x picture width beyond it
        const float V_END_TOL_PX    = 25.0f; // the corner must be on the EXTENSION of both lines (not in their middle)
        const float V_DUP_PX        = 12.0f;  // two outside corners closer than this = the same corner
        const int   MAX_VIRTUAL     = 40;    // at most this many outside corners per picture
        // ---- LINE POINTS (ORB_LINE_POINTS=1): points along each line ----
        const float LP_STEP_PX      = 40.0f; // one point every ~40 px along a line (+ its two ends)
        const int   LP_MAX_PER_LINE = 8;     // at most this many points on one line
        const int   MAX_LINE_POINTS = 150;   // at most this many line points per picture
        const float LP_DUP_PX       = 8.0f;  // skip a line point this close to an ORB point / another line point
        const float LP_END_IN_PX    = 4.0f;  // the end points are pulled this far INTO the line (the very end is blurry)
        // ---- REAL CORNERS (ORB_LC_JUNCTION=1) ----
        const float J_END_PX        = 20.0f; // a line "ends at the corner" if its nearest end is this close to it
        const float J_MIN_LEN_PX    = 30.0f; // each line must go at least this far away from the corner (for the descriptor)

        struct Seg { cv::Point2f a, b; float ang, rho, len; };

        static void lineParams(const cv::Point2f& a, const cv::Point2f& b, float& ang, float& rho)
        {
            ang = std::atan2(b.y - a.y, b.x - a.x) * 180.0f / (float)CV_PI;
            if(ang < 0) ang += 180.0f;
            if(ang >= 180.0f) ang -= 180.0f;
            const float r = ang * (float)CV_PI / 180.0f;
            rho = -std::sin(r) * a.x + std::cos(r) * a.y;
        }

        static float distToSeg(const cv::Point2f& p, const Seg& s)
        {
            const cv::Point2f v = s.b - s.a;
            const float L2 = v.dot(v);
            float t = L2 > 0 ? (p - s.a).dot(v) / L2 : 0.f;
            t = std::max(0.f, std::min(1.f, t));
            const cv::Point2f q = s.a + t * v;
            return (float)cv::norm(p - q);
        }

        // LSD -> long segments -> joined lines (pieces on the same straight line become one)
        static std::vector<Seg> findLines(const cv::Mat& img, int& nSegs)
        {
            cv::Mat small;
            cv::resize(img, small, cv::Size(), LSD_SCALE, LSD_SCALE, cv::INTER_AREA);
            static cv::Ptr<cv::LineSegmentDetector> lsd = cv::createLineSegmentDetector(cv::LSD_REFINE_STD);
            std::vector<cv::Vec4f> raw;
            lsd->detect(small, raw);

            const float diag = std::sqrt((float)img.cols * img.cols + (float)img.rows * img.rows);
            std::vector<Seg> segs;
            for(const cv::Vec4f& l : raw)
            {
                Seg s;
                s.a = cv::Point2f(l[0], l[1]) / LSD_SCALE;
                s.b = cv::Point2f(l[2], l[3]) / LSD_SCALE;
                s.len = (float)cv::norm(s.b - s.a);
                if(s.len < MIN_SEG_FRAC * diag) continue;
                lineParams(s.a, s.b, s.ang, s.rho);
                segs.push_back(s);
            }
            nSegs = (int)segs.size();
            std::sort(segs.begin(), segs.end(), [](const Seg& x, const Seg& y){ return x.len > y.len; });

            // join pieces of the same line
            std::vector<std::vector<cv::Point2f> > groups;
            std::vector<Seg> ref;
            for(const Seg& s : segs)
            {
                bool joined = false;
                for(size_t g = 0; g < ref.size(); g++)
                {
                    float da = std::fabs(s.ang - ref[g].ang); da = std::min(da, 180.f - da);
                    const float rr = (std::fabs(s.ang - ref[g].ang) < 90.f) ? s.rho : -s.rho;
                    if(da < MERGE_DEG && std::fabs(rr - ref[g].rho) < MERGE_PX)
                    {
                        groups[g].push_back(s.a); groups[g].push_back(s.b); joined = true; break;
                    }
                }
                if(!joined) { ref.push_back(s); groups.push_back({s.a, s.b}); }
            }
            std::vector<Seg> lines;
            for(const auto& pts : groups)
            {
                cv::Vec4f fl;
                cv::fitLine(pts, fl, cv::DIST_L2, 0, 0.01, 0.01);
                const cv::Point2f d(fl[0], fl[1]), p0(fl[2], fl[3]);
                float tmin = 1e9f, tmax = -1e9f;
                for(const cv::Point2f& p : pts) { const float t = (p - p0).dot(d); tmin = std::min(tmin, t); tmax = std::max(tmax, t); }
                Seg L; L.a = p0 + tmin * d; L.b = p0 + tmax * d; L.len = tmax - tmin;
                if(L.len < MIN_LINE_FRAC * diag) continue;
                lineParams(L.a, L.b, L.ang, L.rho);
                lines.push_back(L);
            }
            return lines;
        }
    } // namespace lc

    namespace lcv   // descriptor of an OUTSIDE corner, made from its two lines
    {
        static inline int sampleAt(const cv::Mat& im, float x, float y)
        {
            const int xi = std::min(std::max(cvRound(x), 0), im.cols - 1);
            const int yi = std::min(std::max(cvRound(y), 0), im.rows - 1);
            return im.at<uchar>(yi, xi);
        }

        // 24 samples along one line: 4 positions from the line's near end (toward the far end),
        // 3 distances on its LEFT side and 3 on its RIGHT side
        static void lineSamples(const cv::Mat& im, const cv::Point2f& nearEnd, const cv::Point2f& d, float len,
                                int L[4][3], int R[4][3])
        {
            static const float T[4] = {6.f, 16.f, 30.f, 48.f};
            static const float S[3] = {3.f, 7.f, 12.f};
            const cv::Point2f n(-d.y, d.x);
            for(int ti = 0; ti < 4; ti++)
            {
                const float t = std::min(T[ti], std::max(2.f, len - 2.f));
                const cv::Point2f p = nearEnd + t * d;
                for(int si = 0; si < 3; si++)
                {
                    L[ti][si] = sampleAt(im, p.x + S[si] * n.x, p.y + S[si] * n.y);
                    R[ti][si] = sampleAt(im, p.x - S[si] * n.x, p.y - S[si] * n.y);
                }
            }
        }

        struct Bits
        {
            uchar b[32]; int k;
            Bits() : k(0) { std::memset(b, 0, 32); }
            void put(bool v) { if(k < 256) { if(v) b[k >> 3] |= (uchar)(1 << (k & 7)); k++; } }
        };

        static void lineBits(Bits& B, int L[4][3], int R[4][3])          // 80 bits
        {
            for(int t = 0; t < 4; t++)                                  // 36: left vs right, same place
                for(int s = 0; s < 3; s++)
                    for(int s2 = 0; s2 < 3; s2++)
                        B.put(L[t][s] > R[t][s2]);
            for(int t = 0; t < 4; t++)                                  // 36: left vs right, next place
                for(int s = 0; s < 3; s++)
                    for(int s2 = 0; s2 < 3; s2++)
                        B.put(L[t][s] > R[(t + 1) % 4][s2]);
            const int P[4][2] = {{0,1},{1,2},{2,3},{0,3}};               // 8: changes ALONG the line
            for(int q = 0; q < 4; q++)
            {
                B.put(L[P[q][0]][1] > L[P[q][1]][1] + 4);
                B.put(R[P[q][0]][1] > R[P[q][1]][1] + 4);
            }
        }

        // c = the corner; (nearA, dA, lenA) and (nearB, dB, lenB): each line's visible end nearest to the corner,
        // its direction pointing AWAY from the corner, and its length. Returns kp.angle (bisector, degrees).
        static float describe(const cv::Mat& im, const cv::Point2f& c,
                              cv::Point2f nearA, cv::Point2f dA, float lenA,
                              cv::Point2f nearB, cv::Point2f dB, float lenB, uchar* out)
        {
            if(dA.x * dB.y - dA.y * dB.x < 0)                           // fixed order: B is counter-clockwise from A
            { std::swap(nearA, nearB); std::swap(dA, dB); std::swap(lenA, lenB); }
            int LA[4][3], RA[4][3], LB[4][3], RB[4][3];
            lineSamples(im, nearA, dA, lenA, LA, RA);
            lineSamples(im, nearB, dB, lenB, LB, RB);
            Bits B;
            const float between = std::acos(std::max(-1.f, std::min(1.f, dA.dot(dB)))) * 180.f / (float)CV_PI;
            for(int i = 0; i < 32; i++) B.put(between > (i + 0.5f) * 180.f / 32.f);       // 32: angle between lines
            cv::Point2f bis = dA + dB;
            if(cv::norm(bis) < 1e-6) bis = cv::Point2f(-dA.y, dA.x);
            float theta = std::atan2(bis.y, bis.x) * 180.f / (float)CV_PI;
            if(theta < 0) theta += 360.f;
            for(int i = 0; i < 32; i++)                                                     // 32: corner direction
            {
                float a = theta - i * 11.25f; while(a < 0) a += 360.f; while(a >= 360.f) a -= 360.f;
                B.put(a < 180.f);
            }
            lineBits(B, LA, RA);                                                           // 80
            lineBits(B, LB, RB);                                                           // 80
            for(int t = 0; t < 4; t++)                                                     // 32: line A vs line B
                for(int s = 0; s < 2; s++)
                {
                    B.put(LA[t][s] > LB[t][s]); B.put(RA[t][s] > RB[t][s]);
                    B.put(LA[t][s] > RB[t][s]); B.put(RA[t][s] > LB[t][s]);
                }
            std::memcpy(out, B.b, 32);
            return theta;
        }
    } // namespace lcv

    // Finds the lines once, then:
    //  - corners INSIDE the picture  -> added to keys0 (normal ORB descriptor later)
    //  - corners OUTSIDE the picture -> mvVirtualKeys + mVirtualDesc (appended at the end of operator())
    void ORBextractor::AddLineCorners(std::vector<cv::KeyPoint>& keys0)
    {
        gLastLineCorners = gLastLineSegments = gLastLineVirtual = 0;
        mvVirtualKeys.clear();
        mVirtualDesc.release();
        const cv::Mat& img = mvImagePyramid[0];
        int nSegs = 0;
        std::vector<lc::Seg> lines = lc::findLines(img, nSegs);
        gLastLineSegments = nSegs;

        const float minX = EDGE_THRESHOLD, minY = EDGE_THRESHOLD;
        const float maxX = img.cols - EDGE_THRESHOLD - 1, maxY = img.rows - EDGE_THRESHOLD - 1;
        const float mX = LINE_VIRTUAL_MARGIN * img.cols, mY = LINE_VIRTUAL_MARGIN * img.rows;
        const float diag = std::sqrt((float)img.cols * img.cols + (float)img.rows * img.rows);
        const bool doVirtual = LineVirtualEnabled();
        const int  jMode = LineJunctionMode();          // 0 off, 1 = ORB descriptor, 2 = line descriptor
        const bool doJunction = jMode > 0;
        cv::Mat blurred;
        if(doVirtual || doJunction) cv::GaussianBlur(img, blurred, cv::Size(5, 5), 1.5);

        std::vector<cv::KeyPoint> added;
        std::vector<cv::Mat> vdesc;
        // REAL CORNERS (junction mode): inside corners with the LINE descriptor. They go out with the
        // outside corners (own descriptor, appended at the end), but keep class_id = LINE_CORNER_ID
        // and octave 0, so they are counted / drawn as INSIDE corners.
        std::vector<cv::KeyPoint> jKeys;
        std::vector<cv::Mat> jDesc;

        // how many other lines does each line really cross (inside the picture, near both segments)?
        std::vector<int> nCross(lines.size(), 0), nUsed(lines.size(), 0);
        for(size_t i = 0; i < lines.size(); i++)
            for(size_t j = i + 1; j < lines.size(); j++)
            {
                float da = std::fabs(lines[i].ang - lines[j].ang); da = std::min(da, 180.f - da);
                if(da < lc::MIN_CROSS_DEG) continue;
                const cv::Point2f p = lines[i].a, r = lines[i].b - lines[i].a;
                const cv::Point2f q = lines[j].a, s = lines[j].b - lines[j].a;
                const float den = r.x * s.y - r.y * s.x;
                if(std::fabs(den) < 1e-6f) continue;
                const cv::Point2f c = p + (((q.x - p.x) * s.y - (q.y - p.y) * s.x) / den) * r;
                if(lc::distToSeg(c, lines[i]) <= lc::NEAR_END_PX && lc::distToSeg(c, lines[j]) <= lc::NEAR_END_PX)
                { nCross[i]++; nCross[j]++; }
            }

        for(size_t i = 0; i < lines.size(); i++)
            for(size_t j = i + 1; j < lines.size(); j++)
            {
                if(nCross[i] >= lc::REPEAT_LINE || nCross[j] >= lc::REPEAT_LINE) continue;   // blinds, grids
                if(nUsed[i] >= lc::MAX_PER_LINE || nUsed[j] >= lc::MAX_PER_LINE) continue;
                float da = std::fabs(lines[i].ang - lines[j].ang); da = std::min(da, 180.f - da);
                if(da < lc::MIN_CROSS_DEG) continue;
                const cv::Point2f p = lines[i].a, r = lines[i].b - lines[i].a;
                const cv::Point2f q = lines[j].a, s = lines[j].b - lines[j].a;
                const float den = r.x * s.y - r.y * s.x;
                if(std::fabs(den) < 1e-6f) continue;
                const float t = ((q.x - p.x) * s.y - (q.y - p.y) * s.x) / den;
                const cv::Point2f c = p + t * r;                         // the crossing point
                const bool inside = !(c.x < minX || c.x > maxX || c.y < minY || c.y > maxY);

                if(inside && doJunction)
                {
                    // ---------------- REAL CORNER (both lines END at the crossing) ----------------
                    if((int)(jKeys.size() + added.size()) >= lc::MAX_CORNERS) continue;
                    const lc::Seg* Ls[2] = {&lines[i], &lines[j]};
                    cv::Point2f nearE[2], dir[2]; float len[2]; bool ok = true;
                    for(int k = 0; k < 2 && ok; k++)
                    {
                        const lc::Seg& L = *Ls[k];
                        const float da_ = (float)cv::norm(c - L.a), db_ = (float)cv::norm(c - L.b);
                        if(jMode == 3)                                   // step 3: any crossing near both segments
                        {
                            if(lc::distToSeg(c, L) > lc::NEAR_END_PX) { ok = false; break; }
                        }
                        else if(std::min(da_, db_) > lc::J_END_PX) { ok = false; break; }   // the line passes by, does not end here
                        nearE[k] = da_ < db_ ? L.a : L.b;
                        const cv::Point2f farE = da_ < db_ ? L.b : L.a;   // the LONGER side from the corner
                        len[k] = L.len;
                        if(L.len < lc::J_MIN_LEN_PX) { ok = false; break; }
                        dir[k] = (farE - nearE[k]) * (1.f / std::max(1e-3f, L.len));   // pointing AWAY from the corner
                    }
                    if(!ok) continue;
                    bool dup = false;
                    const bool skipOrbDup = lc::LcMore() && jMode >= 2;   // line descriptor != ORB descriptor -> keep both
                    if(!skipOrbDup)
                        for(const cv::KeyPoint& k : keys0)                // ORB already has a point here -> leave it to ORB
                            if(std::fabs(k.pt.x - c.x) < lc::DUP_PX && std::fabs(k.pt.y - c.y) < lc::DUP_PX) { dup = true; break; }
                    for(size_t q = 0; q < jKeys.size() && !dup; q++)
                        if(std::fabs(jKeys[q].pt.x - c.x) < lc::DUP_PX && std::fabs(jKeys[q].pt.y - c.y) < lc::DUP_PX) dup = true;
                    for(size_t q = 0; q < added.size() && !dup; q++)
                        if(std::fabs(added[q].pt.x - c.x) < lc::DUP_PX && std::fabs(added[q].pt.y - c.y) < lc::DUP_PX) dup = true;
                    if(dup) continue;
                    if(jMode == 1)                                        // step 1: normal ORB descriptor (computed later)
                    {
                        added.push_back(cv::KeyPoint(c, (float)PATCH_SIZE, -1.f, 1000.f + da, 0, LINE_CORNER_ID));
                        nUsed[i]++; nUsed[j]++;
                        continue;
                    }
                    cv::Mat d(1, 32, CV_8U);                              // step 2: LINE descriptor
                    // the descriptor starts at the corner itself (not at the detected line ends)
                    const float theta = lcv::describe(blurred, c, c, dir[0], len[0], c, dir[1], len[1], d.ptr<uchar>(0));
                    jKeys.push_back(cv::KeyPoint(c, (float)PATCH_SIZE, theta, 1000.f + da, 0, LINE_CORNER_ID));
                    jDesc.push_back(d);
                    nUsed[i]++; nUsed[j]++;
                    continue;
                }

                if(inside)
                {
                    if((int)added.size() >= lc::MAX_CORNERS) continue;
                    if(lc::distToSeg(c, lines[i]) > lc::NEAR_END_PX || lc::distToSeg(c, lines[j]) > lc::NEAR_END_PX)
                        continue;                                       // not a real corner of both edges
                    bool dup = false;
                    for(const cv::KeyPoint& k : keys0)
                        if(std::fabs(k.pt.x - c.x) < lc::DUP_PX && std::fabs(k.pt.y - c.y) < lc::DUP_PX) { dup = true; break; }
                    for(const cv::KeyPoint& k : added)
                        if(!dup && std::fabs(k.pt.x - c.x) < lc::DUP_PX && std::fabs(k.pt.y - c.y) < lc::DUP_PX) dup = true;
                    if(dup) continue;
                    added.push_back(cv::KeyPoint(c, (float)PATCH_SIZE, -1.f, 1000.f + da, 0, LINE_CORNER_ID));
                    nUsed[i]++; nUsed[j]++;
                    continue;
                }

                // ---------------- OUTSIDE the picture ----------------
                if(!doVirtual || (int)mvVirtualKeys.size() >= lc::MAX_VIRTUAL) continue;
                if(da < lc::V_MIN_CROSS_DEG) continue;
                if(c.x < -mX || c.x > img.cols + mX || c.y < -mY || c.y > img.rows + mY) continue;
                const lc::Seg* Ls[2] = {&lines[i], &lines[j]};
                cv::Point2f nearE[2], dir[2]; float len[2]; bool ok = true;
                for(int k = 0; k < 2 && ok; k++)
                {
                    const lc::Seg& L = *Ls[k];
                    len[k] = L.len;
                    if(L.len < lc::V_MIN_LINE_FRAC * diag) { ok = false; break; }
                    const float da_ = (float)cv::norm(c - L.a), db_ = (float)cv::norm(c - L.b);
                    nearE[k] = da_ < db_ ? L.a : L.b;
                    const cv::Point2f farE = da_ < db_ ? L.b : L.a;
                    dir[k] = (farE - nearE[k]) * (1.f / std::max(1e-3f, L.len));
                    // the corner must be on the extension BEYOND the near end (not in the middle of the line)
                    const float along = (c - nearE[k]).dot(dir[k]);           // < 0 = beyond the near end
                    if(along > lc::V_END_TOL_PX) { ok = false; break; }
                    const float extrap = (float)cv::norm(c - nearE[k]);
                    if(extrap > lc::V_MAX_EXTRAP * L.len || extrap > lc::V_MAX_EXTRAP_W * img.cols) ok = false;
                }
                if(!ok) continue;
                bool dup = false;
                for(const cv::KeyPoint& k : mvVirtualKeys)
                    if(std::fabs(k.pt.x - c.x) < lc::V_DUP_PX && std::fabs(k.pt.y - c.y) < lc::V_DUP_PX) { dup = true; break; }
                if(dup) continue;
                cv::Mat d(1, 32, CV_8U);
                const float theta = lcv::describe(blurred, c, nearE[0], dir[0], len[0], nearE[1], dir[1], len[1], d.ptr<uchar>(0));
                // octave 3: a corner computed far from what is seen is less exact -> larger allowed error and search window
                mvVirtualKeys.push_back(cv::KeyPoint(c, (float)PATCH_SIZE, theta, 500.f + da, LINE_VIRTUAL_OCTAVE, LINE_VIRTUAL_ID));
                vdesc.push_back(d);
                nUsed[i]++; nUsed[j]++;
            }
        // ---------------- LINE POINTS: points ALONG the lines, not only where they cross ----------------
        // Plain white walls give few crossings, but many lines. Each line gives its two ends + a point every
        // ~40 px. They get a normal ORB descriptor (like the crossings), so the rest of ORB-SLAM3 is unchanged.
        if(LinePointsEnabled() && !doJunction)
        {
            // ORB_LP_ENDS=1 -> only the TWO END points of each line (unique spots, like crossings).
            //   The middle points look the same all along the line and were tracked only ~3% of the time.
            static int endsOnly = -1;
            if(endsOnly < 0)
            {
                const char* e = std::getenv("ORB_LP_ENDS");
                endsOnly = (e && e[0] == '1') ? 1 : 0;
                std::cout << "[LineCorners] line points: " << (endsOnly ? "ENDS ONLY (ORB_LP_ENDS=1)" : "ends + every ~40 px")
                          << std::endl;
            }
            int nPts = 0;
            for(size_t i = 0; i < lines.size() && nPts < lc::MAX_LINE_POINTS; i++)
            {
                if(nCross[i] >= lc::REPEAT_LINE) continue;              // blinds / grids: all the same, skip
                const lc::Seg& L = lines[i];
                if(L.len < 2.f * lc::LP_END_IN_PX + 1.f) continue;
                const cv::Point2f d = (L.b - L.a) * (1.f / std::max(1e-3f, L.len));
                const int nSteps = std::min(lc::LP_MAX_PER_LINE - 1, std::max(1, (int)(L.len / lc::LP_STEP_PX)));
                for(int k = 0; k <= nSteps && nPts < lc::MAX_LINE_POINTS; k++)
                {
                    if(endsOnly && k != 0 && k != nSteps) continue;        // ends only: skip the middle points
                    const float t = lc::LP_END_IN_PX + (L.len - 2.f * lc::LP_END_IN_PX) * k / (float)nSteps;
                    const cv::Point2f c = L.a + t * d;
                    if(c.x < minX || c.x > maxX || c.y < minY || c.y > maxY) continue;
                    bool dup = false;
                    for(const cv::KeyPoint& kp : keys0)
                        if(std::fabs(kp.pt.x - c.x) < lc::LP_DUP_PX && std::fabs(kp.pt.y - c.y) < lc::LP_DUP_PX) { dup = true; break; }
                    for(size_t q = 0; q < added.size() && !dup; q++)
                        if(std::fabs(added[q].pt.x - c.x) < lc::LP_DUP_PX && std::fabs(added[q].pt.y - c.y) < lc::LP_DUP_PX) dup = true;
                    if(dup) continue;
                    added.push_back(cv::KeyPoint(c, (float)PATCH_SIZE, -1.f, 800.f, 0, LINE_CORNER_ID));
                    nPts++;
                }
            }
        }

        keys0.insert(keys0.end(), added.begin(), added.end());
        gLastLineVirtual = (int)mvVirtualKeys.size();               // outside corners only
        // real corners (junction mode) go out together with the outside corners (own descriptor)
        mvVirtualKeys.insert(mvVirtualKeys.end(), jKeys.begin(), jKeys.end());
        vdesc.insert(vdesc.end(), jDesc.begin(), jDesc.end());
        gLastLineCorners = (int)added.size() + (int)jKeys.size();  // inside corners (ORB-descriptor + real corners)
        if(!vdesc.empty()) cv::vconcat(vdesc, mVirtualDesc);
    }

    void ORBextractor::ComputeKeyPointsOctTree(vector<vector<KeyPoint> >& allKeypoints)
    {
        allKeypoints.resize(nlevels);
        gLastWeakCells = 0;
        const std::vector<int>& weakTh = WeakThresholds();     // empty = switch off (as before)

        const float W = 35;

        for (int level = 0; level < nlevels; ++level)
        {
            const int minBorderX = EDGE_THRESHOLD-3;
            const int minBorderY = minBorderX;
            const int maxBorderX = mvImagePyramid[level].cols-EDGE_THRESHOLD+3;
            const int maxBorderY = mvImagePyramid[level].rows-EDGE_THRESHOLD+3;

            vector<cv::KeyPoint> vToDistributeKeys;
            vToDistributeKeys.reserve(nfeatures*10);

            const float width = (maxBorderX-minBorderX);
            const float height = (maxBorderY-minBorderY);

            const int nCols = width/W;
            const int nRows = height/W;
            const int wCell = ceil(width/nCols);
            const int hCell = ceil(height/nRows);

            for(int i=0; i<nRows; i++)
            {
                const float iniY =minBorderY+i*hCell;
                float maxY = iniY+hCell+6;

                if(iniY>=maxBorderY-3)
                    continue;
                if(maxY>maxBorderY)
                    maxY = maxBorderY;

                for(int j=0; j<nCols; j++)
                {
                    const float iniX =minBorderX+j*wCell;
                    float maxX = iniX+wCell+6;
                    if(iniX>=maxBorderX-6)
                        continue;
                    if(maxX>maxBorderX)
                        maxX = maxBorderX;

                    vector<cv::KeyPoint> vKeysCell;

                    FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                         vKeysCell,iniThFAST,true);

                    /*if(bRight && j <= 13){
                        FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                             vKeysCell,10,true);
                    }
                    else if(!bRight && j >= 16){
                        FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                             vKeysCell,10,true);
                    }
                    else{
                        FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                             vKeysCell,iniThFAST,true);
                    }*/


                    if(vKeysCell.empty())
                    {
                        FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                             vKeysCell,minThFAST,true);
                        /*if(bRight && j <= 13){
                            FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                                 vKeysCell,5,true);
                        }
                        else if(!bRight && j >= 16){
                            FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                                 vKeysCell,5,true);
                        }
                        else{
                            FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                                 vKeysCell,minThFAST,true);
                        }*/
                    }

                    // WEAK TEXTURE: still empty -> try the lower thresholds (only if switched on)
                    if(vKeysCell.empty() && !weakTh.empty())
                    {
                        for(int th : weakTh)
                        {
                            FAST(mvImagePyramid[level].rowRange(iniY,maxY).colRange(iniX,maxX),
                                 vKeysCell, th, true);
                            if(!vKeysCell.empty()) { gLastWeakCells++; break; }
                        }
                    }

                    if(!vKeysCell.empty())
                    {
                        for(vector<cv::KeyPoint>::iterator vit=vKeysCell.begin(); vit!=vKeysCell.end();vit++)
                        {
                            (*vit).pt.x+=j*wCell;
                            (*vit).pt.y+=i*hCell;
                            vToDistributeKeys.push_back(*vit);
                        }
                    }

                }
            }

            vector<KeyPoint> & keypoints = allKeypoints[level];
            keypoints.reserve(nfeatures);

            keypoints = DistributeOctTree(vToDistributeKeys, minBorderX, maxBorderX,
                                          minBorderY, maxBorderY,mnFeaturesPerLevel[level], level);

            const int scaledPatchSize = PATCH_SIZE*mvScaleFactor[level];

            // Add border to coordinates and scale information
            const int nkps = keypoints.size();
            for(int i=0; i<nkps ; i++)
            {
                keypoints[i].pt.x+=minBorderX;
                keypoints[i].pt.y+=minBorderY;
                keypoints[i].octave=level;
                keypoints[i].size = scaledPatchSize;
            }
        }

        // LINE CORNERS (project addition): extra keypoints where two straight edges cross
        if(LineCornersEnabled())
            AddLineCorners(allKeypoints[0]);
        else
        {
            gLastLineCorners = gLastLineSegments = gLastLineVirtual = 0;
            mvVirtualKeys.clear();
            mVirtualDesc.release();
        }

        // compute orientations
        for (int level = 0; level < nlevels; ++level)
            computeOrientation(mvImagePyramid[level], allKeypoints[level], umax);
    }

    void ORBextractor::ComputeKeyPointsOld(std::vector<std::vector<KeyPoint> > &allKeypoints)
    {
        allKeypoints.resize(nlevels);

        float imageRatio = (float)mvImagePyramid[0].cols/mvImagePyramid[0].rows;

        for (int level = 0; level < nlevels; ++level)
        {
            const int nDesiredFeatures = mnFeaturesPerLevel[level];

            const int levelCols = sqrt((float)nDesiredFeatures/(5*imageRatio));
            const int levelRows = imageRatio*levelCols;

            const int minBorderX = EDGE_THRESHOLD;
            const int minBorderY = minBorderX;
            const int maxBorderX = mvImagePyramid[level].cols-EDGE_THRESHOLD;
            const int maxBorderY = mvImagePyramid[level].rows-EDGE_THRESHOLD;

            const int W = maxBorderX - minBorderX;
            const int H = maxBorderY - minBorderY;
            const int cellW = ceil((float)W/levelCols);
            const int cellH = ceil((float)H/levelRows);

            const int nCells = levelRows*levelCols;
            const int nfeaturesCell = ceil((float)nDesiredFeatures/nCells);

            vector<vector<vector<KeyPoint> > > cellKeyPoints(levelRows, vector<vector<KeyPoint> >(levelCols));

            vector<vector<int> > nToRetain(levelRows,vector<int>(levelCols,0));
            vector<vector<int> > nTotal(levelRows,vector<int>(levelCols,0));
            vector<vector<bool> > bNoMore(levelRows,vector<bool>(levelCols,false));
            vector<int> iniXCol(levelCols);
            vector<int> iniYRow(levelRows);
            int nNoMore = 0;
            int nToDistribute = 0;


            float hY = cellH + 6;

            for(int i=0; i<levelRows; i++)
            {
                const float iniY = minBorderY + i*cellH - 3;
                iniYRow[i] = iniY;

                if(i == levelRows-1)
                {
                    hY = maxBorderY+3-iniY;
                    if(hY<=0)
                        continue;
                }

                float hX = cellW + 6;

                for(int j=0; j<levelCols; j++)
                {
                    float iniX;

                    if(i==0)
                    {
                        iniX = minBorderX + j*cellW - 3;
                        iniXCol[j] = iniX;
                    }
                    else
                    {
                        iniX = iniXCol[j];
                    }


                    if(j == levelCols-1)
                    {
                        hX = maxBorderX+3-iniX;
                        if(hX<=0)
                            continue;
                    }


                    Mat cellImage = mvImagePyramid[level].rowRange(iniY,iniY+hY).colRange(iniX,iniX+hX);

                    cellKeyPoints[i][j].reserve(nfeaturesCell*5);

                    FAST(cellImage,cellKeyPoints[i][j],iniThFAST,true);

                    if(cellKeyPoints[i][j].size()<=3)
                    {
                        cellKeyPoints[i][j].clear();

                        FAST(cellImage,cellKeyPoints[i][j],minThFAST,true);
                    }


                    const int nKeys = cellKeyPoints[i][j].size();
                    nTotal[i][j] = nKeys;

                    if(nKeys>nfeaturesCell)
                    {
                        nToRetain[i][j] = nfeaturesCell;
                        bNoMore[i][j] = false;
                    }
                    else
                    {
                        nToRetain[i][j] = nKeys;
                        nToDistribute += nfeaturesCell-nKeys;
                        bNoMore[i][j] = true;
                        nNoMore++;
                    }

                }
            }


            // Retain by score

            while(nToDistribute>0 && nNoMore<nCells)
            {
                int nNewFeaturesCell = nfeaturesCell + ceil((float)nToDistribute/(nCells-nNoMore));
                nToDistribute = 0;

                for(int i=0; i<levelRows; i++)
                {
                    for(int j=0; j<levelCols; j++)
                    {
                        if(!bNoMore[i][j])
                        {
                            if(nTotal[i][j]>nNewFeaturesCell)
                            {
                                nToRetain[i][j] = nNewFeaturesCell;
                                bNoMore[i][j] = false;
                            }
                            else
                            {
                                nToRetain[i][j] = nTotal[i][j];
                                nToDistribute += nNewFeaturesCell-nTotal[i][j];
                                bNoMore[i][j] = true;
                                nNoMore++;
                            }
                        }
                    }
                }
            }

            vector<KeyPoint> & keypoints = allKeypoints[level];
            keypoints.reserve(nDesiredFeatures*2);

            const int scaledPatchSize = PATCH_SIZE*mvScaleFactor[level];

            // Retain by score and transform coordinates
            for(int i=0; i<levelRows; i++)
            {
                for(int j=0; j<levelCols; j++)
                {
                    vector<KeyPoint> &keysCell = cellKeyPoints[i][j];
                    KeyPointsFilter::retainBest(keysCell,nToRetain[i][j]);
                    if((int)keysCell.size()>nToRetain[i][j])
                        keysCell.resize(nToRetain[i][j]);


                    for(size_t k=0, kend=keysCell.size(); k<kend; k++)
                    {
                        keysCell[k].pt.x+=iniXCol[j];
                        keysCell[k].pt.y+=iniYRow[i];
                        keysCell[k].octave=level;
                        keysCell[k].size = scaledPatchSize;
                        keypoints.push_back(keysCell[k]);
                    }
                }
            }

            if((int)keypoints.size()>nDesiredFeatures)
            {
                KeyPointsFilter::retainBest(keypoints,nDesiredFeatures);
                keypoints.resize(nDesiredFeatures);
            }
        }

        // and compute orientations
        for (int level = 0; level < nlevels; ++level)
            computeOrientation(mvImagePyramid[level], allKeypoints[level], umax);
    }

    static void computeDescriptors(const Mat& image, vector<KeyPoint>& keypoints, Mat& descriptors,
                                   const vector<Point>& pattern)
    {
        descriptors = Mat::zeros((int)keypoints.size(), 32, CV_8UC1);

        for (size_t i = 0; i < keypoints.size(); i++)
            computeOrbDescriptor(keypoints[i], image, &pattern[0], descriptors.ptr((int)i));
    }

    int ORBextractor::operator()( InputArray _image, InputArray _mask, vector<KeyPoint>& _keypoints,
                                  OutputArray _descriptors, std::vector<int> &vLappingArea)
    {
        //cout << "[ORBextractor]: Max Features: " << nfeatures << endl;
        if(_image.empty())
            return -1;

        Mat image = _image.getMat();
        assert(image.type() == CV_8UC1 );

        // Pre-compute the scale pyramid
        ComputePyramid(image);

        vector < vector<KeyPoint> > allKeypoints;
        ComputeKeyPointsOctTree(allKeypoints);
        //ComputeKeyPointsOld(allKeypoints);

        Mat descriptors;

        int nkeypoints = 0;
        for (int level = 0; level < nlevels; ++level)
            nkeypoints += (int)allKeypoints[level].size();
        if( nkeypoints == 0 )
            _descriptors.release();
        else
        {
            _descriptors.create(nkeypoints, 32, CV_8U);
            descriptors = _descriptors.getMat();
        }

        //_keypoints.clear();
        //_keypoints.reserve(nkeypoints);
        _keypoints = vector<cv::KeyPoint>(nkeypoints);

        int offset = 0;
        //Modified for speeding up stereo fisheye matching
        int monoIndex = 0, stereoIndex = nkeypoints-1;
        for (int level = 0; level < nlevels; ++level)
        {
            vector<KeyPoint>& keypoints = allKeypoints[level];
            int nkeypointsLevel = (int)keypoints.size();

            if(nkeypointsLevel==0)
                continue;

            // preprocess the resized image
            Mat workingMat = mvImagePyramid[level].clone();
            GaussianBlur(workingMat, workingMat, Size(7, 7), 2, 2, BORDER_REFLECT_101);

            // Compute the descriptors
            //Mat desc = descriptors.rowRange(offset, offset + nkeypointsLevel);
            Mat desc = cv::Mat(nkeypointsLevel, 32, CV_8U);
            computeDescriptors(workingMat, keypoints, desc, pattern);

            offset += nkeypointsLevel;


            float scale = mvScaleFactor[level]; //getScale(level, firstLevel, scaleFactor);
            int i = 0;
            for (vector<KeyPoint>::iterator keypoint = keypoints.begin(),
                         keypointEnd = keypoints.end(); keypoint != keypointEnd; ++keypoint){

                // Scale keypoint coordinates
                if (level != 0){
                    keypoint->pt *= scale;
                }

                if(keypoint->pt.x >= vLappingArea[0] && keypoint->pt.x <= vLappingArea[1]){
                    _keypoints.at(stereoIndex) = (*keypoint);
                    desc.row(i).copyTo(descriptors.row(stereoIndex));
                    stereoIndex--;
                }
                else{
                    _keypoints.at(monoIndex) = (*keypoint);
                    desc.row(i).copyTo(descriptors.row(monoIndex));
                    monoIndex++;
                }
                i++;
            }
        }
        // LINE CORNERS: append the corners OUTSIDE the picture (own descriptor, coordinates outside the image)
        if(!mvVirtualKeys.empty() && mVirtualDesc.rows == (int)mvVirtualKeys.size())
        {
            cv::Mat old = descriptors.empty() ? cv::Mat(0, 32, CV_8U) : descriptors.clone();
            const int nAll = nkeypoints + (int)mvVirtualKeys.size();
            _descriptors.create(nAll, 32, CV_8U);
            cv::Mat all = _descriptors.getMat();
            if(nkeypoints > 0) old.copyTo(all.rowRange(0, nkeypoints));
            mVirtualDesc.copyTo(all.rowRange(nkeypoints, nAll));
            _keypoints.insert(_keypoints.end(), mvVirtualKeys.begin(), mvVirtualKeys.end());
        }
        //cout << "[ORBextractor]: extracted " << _keypoints.size() << " KeyPoints" << endl;
        return monoIndex;
    }

    void ORBextractor::ComputePyramid(cv::Mat image)
    {
        for (int level = 0; level < nlevels; ++level)
        {
            float scale = mvInvScaleFactor[level];
            Size sz(cvRound((float)image.cols*scale), cvRound((float)image.rows*scale));
            Size wholeSize(sz.width + EDGE_THRESHOLD*2, sz.height + EDGE_THRESHOLD*2);
            Mat temp(wholeSize, image.type()), masktemp;
            mvImagePyramid[level] = temp(Rect(EDGE_THRESHOLD, EDGE_THRESHOLD, sz.width, sz.height));

            // Compute the resized image
            if( level != 0 )
            {
                resize(mvImagePyramid[level-1], mvImagePyramid[level], sz, 0, 0, INTER_LINEAR);

                copyMakeBorder(mvImagePyramid[level], temp, EDGE_THRESHOLD, EDGE_THRESHOLD, EDGE_THRESHOLD, EDGE_THRESHOLD,
                               BORDER_REFLECT_101+BORDER_ISOLATED);
            }
            else
            {
                copyMakeBorder(image, temp, EDGE_THRESHOLD, EDGE_THRESHOLD, EDGE_THRESHOLD, EDGE_THRESHOLD,
                               BORDER_REFLECT_101);
            }
        }

    }

} //namespace ORB_SLAM
