#include <pcl/io/pcd_io.h>
#include <cstdio>
int main(int argc, char** argv) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (argc != 2 || pcl::io::loadPCDFile(argv[1], cloud) < 0) return 1;
    for (const auto& p : cloud) {
        if (p.z <= 50 || p.z >= 700) continue;
        float xyz[] = {p.x*.001f-5.973287f, p.y*.001f-3.949774f, p.z*.001f-.3f};
        if (std::fwrite(xyz,sizeof(float),3,stdout)!=3) return 2;
    }
}
