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

// f1tenth: Pangolin-free stub. The viewer is never constructed (System is created with
// bUseViewer = false); this only keeps the interface Tracking / System link against.

#include "Viewer.h"

namespace ORB_SLAM3
{

Viewer::Viewer(System* pSystem, FrameDrawer* pFrameDrawer, MapDrawer* pMapDrawer, Tracking* pTracking,
               const string& strSettingPath, Settings* settings)
    : both(false), mpSystem(pSystem), mpFrameDrawer(pFrameDrawer), mpMapDrawer(pMapDrawer), mpTracker(pTracking),
      mT(0), mImageWidth(0), mImageHeight(0), mImageViewerScale(1), mViewpointX(0), mViewpointY(0),
      mViewpointZ(0), mViewpointF(0), mbFinishRequested(false), mbFinished(true), mbStopped(true),
      mbStopRequested(false), mbStopTrack(false) {}

void Viewer::newParameterLoader(Settings*) {}
bool Viewer::ParseViewerParamFile(cv::FileStorage&) { return true; }
void Viewer::Run() {}
void Viewer::RequestFinish() {}
void Viewer::RequestStop() {}
bool Viewer::isFinished() { return true; }
bool Viewer::isStopped() { return true; }
bool Viewer::isStepByStep() { return false; }
void Viewer::Release() {}
bool Viewer::Stop() { return true; }
bool Viewer::CheckFinish() { return true; }
void Viewer::SetFinish() {}

}
