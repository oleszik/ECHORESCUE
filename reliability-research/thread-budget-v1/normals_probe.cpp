#include <pcl/features/normal_3d_omp.h>
#include <pcl/point_types.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <omp.h>

int main() {
  auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int face=0; face<3; ++face)
    for (int row=0; row<24; ++row)
      for (int col=0; col<24; ++col) {
        const float a=.08f*row, b=.08f*col;
        const float noise=.002f*std::sin(row*.73f+col*.19f);
        if (face==0) cloud->emplace_back(a,b,2.f+noise);
        else if(face==1) cloud->emplace_back(3.f+noise,a,b);
        else cloud->emplace_back(a,4.f+noise,b);
      }
  pcl::NormalEstimationOMP<pcl::PointXYZ,pcl::Normal> estimator(8);
  estimator.setInputCloud(cloud); estimator.setKSearch(12);
  pcl::PointCloud<pcl::Normal> output; estimator.compute(output);
  std::cout << std::setprecision(9) << "{\"thread_limit\":" << omp_get_thread_limit() << ",\"normals\":[";
  for (std::size_t i=0;i<output.size();++i) {
    if(i) std::cout << ',';
    const auto &n=output[i];const float values[]={n.normal_x,n.normal_y,n.normal_z,n.curvature};
    std::cout << '[';
    for(int k=0;k<4;++k) { if(k)std::cout << ',';if(std::isfinite(values[k]))std::cout << values[k];else std::cout << "null"; }
    std::cout << ']';
  }
  std::cout << "]}\n";
}
