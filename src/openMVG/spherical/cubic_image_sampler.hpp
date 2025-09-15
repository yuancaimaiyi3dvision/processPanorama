// This file is part of OpenMVG, an Open Multiple View Geometry C++ library.

// Copyright (c) 2020 Pierre MOULON.

// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at http://mozilla.org/MPL/2.0/.

#include "openMVG/spherical/image_resampling.hpp"

#include <array>

namespace openMVG
{
namespace spherical
{

/// Compute a rectilinear camera focal from a given angular desired FoV
double FocalFromPinholeHeight
(
  int h,
  double fov_radian = openMVG::D2R(45) // Camera FoV
)
{
  return h / (2 * tan(fov_radian));
}

const static std::array<openMVG::Mat3,12> GetCubicRotations()
{
  using namespace openMVG;
  return {
    RotationAroundY(D2R(0)) ,   // front
    RotationAroundX(D2R(-30)) * RotationAroundY(D2R(0)) ,
    RotationAroundX(D2R(30)) * RotationAroundY(D2R(0)) ,

    RotationAroundY(D2R(-90)),   // right
    RotationAroundX(D2R(-30)) * RotationAroundY(D2R(-90)) ,
    RotationAroundX(D2R(30)) * RotationAroundY(D2R(-90)) ,

    RotationAroundY(D2R(-180)),  // behind
    RotationAroundX(D2R(-30)) * RotationAroundY(D2R(-180)) ,
    RotationAroundX(D2R(30)) * RotationAroundY(D2R(-180)) ,

    RotationAroundY(D2R(-270)),  // left
    RotationAroundX(D2R(-30)) * RotationAroundY(D2R(-270)) ,
    RotationAroundX(D2R(30)) * RotationAroundY(D2R(-270)) 

    // RotationAroundX(D2R(-90)),   // up
    // RotationAroundX(D2R(+90))    // down
  };
}

openMVG::cameras::Pinhole_Intrinsic ComputeCubicCameraIntrinsics
(
  const int cubic_image_size_width,
  const int cubic_image_size_height,
  const double fov = D2R(45)
)
{
  const double focal_x = spherical::FocalFromPinholeHeight(cubic_image_size_width, D2R(60));
  const double focal_y =  spherical::FocalFromPinholeHeight(cubic_image_size_height,fov);
  const double principal_point_x = cubic_image_size_width / 2;
  const double principal_point_y = cubic_image_size_height / 2;
  return cameras::Pinhole_Intrinsic(cubic_image_size_width,
                                     cubic_image_size_height,
                                     focal_x,
                                     focal_y,
                                     principal_point_x,
                                     principal_point_y);
}

template <typename ImageT, typename SamplerT>
void SphericalToCubic
(
  const ImageT & equirectangular_image,
  const openMVG::cameras::Pinhole_Intrinsic & pinhole_camera,
  std::vector<ImageT> & cube_images,
  const SamplerT sampler = image::Sampler2d<image::SamplerLinear>()
)
{
  const std::array<Mat3, 6> rot_matrix = GetCubicRotations();
  const std::vector<Mat3> rot_matrix_vec(rot_matrix.cbegin(), rot_matrix.cend());
  SphericalToPinholes(
      equirectangular_image,
      pinhole_camera,
      cube_images,
      rot_matrix_vec,
      sampler);
}

} // namespace spherical
} // namespace openMVG
