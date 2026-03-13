#include <iostream>
#include <fstream>
#include <vector>
#include <random>
#include <boost/asio.hpp>
#include <iomanip>
#include <string>
#include <cmath>
const std::string file_path = "/media/redamancyguy/Ext4/random_1_100/";

const double MINX = -16200.1;
const double MINY = -18249;
const double MINZ = -11.3263;
const double MINT = 0;
const double MAXX = 2268.98;
const double MAXY = 26620.2;
const double MAXZ = 47.3114;
const double MAXT = 15194;

const size_t n = static_cast<size_t>(1e6);
struct Range {
    double minx, maxx;
    double miny, maxy;
    double minz, maxz;
    double mint, maxt;
};

Range generateSubRange(double percentage) {

    double ratio = percentage;

    double x_range = (MAXX - MINX) * ratio;
    double y_range = (MAXY - MINY) * ratio;
    double z_range = (MAXZ - MINZ) * ratio;
    double t_range = (MAXT - MINT) * ratio;

    std::random_device rd;
    std::mt19937 gen(rd());
    
    std::uniform_real_distribution<> dis_x(MINX, MAXX - x_range);
    std::uniform_real_distribution<> dis_y(MINY, MAXY - y_range);
    std::uniform_real_distribution<> dis_z(MINZ, MAXZ - z_range);
    std::uniform_real_distribution<> dis_t(MINT, MAXT - t_range);

    double sub_minx = dis_x(gen);
    double sub_maxx = sub_minx + x_range;
    double sub_miny = dis_y(gen);
    double sub_maxy = sub_miny + y_range;
    double sub_minz = dis_z(gen);
    double sub_maxz = sub_minz + z_range;
    double sub_mint = dis_t(gen);
    double sub_maxt = sub_mint + t_range;

    return {sub_minx, sub_maxx, sub_miny, sub_maxy, sub_minz, sub_maxz, sub_mint, sub_maxt};
}

std::atomic<int> count = 0;
std::atomic<int> all = 0;
void write_file(int file_id) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> uniform_dist(0.0, 1.0);
    std::uniform_int_distribution<> int_dist(1, 39);

    std::vector<double> mapped_x(n), mapped_y(n), mapped_z(n), mapped_t(n);
    std::vector<int> mapped_i(n);
    auto sub_range = generateSubRange(0.1);
    for (size_t i = 0; i < n; ++i) {
        double random_x = uniform_dist(gen);
        double random_y = uniform_dist(gen);
        double random_z = uniform_dist(gen);
        double random_t = uniform_dist(gen);

        mapped_x[i] = sub_range.minx + (sub_range.maxx - sub_range.minx) * random_x;
        mapped_y[i] = sub_range.miny + (sub_range.maxy - sub_range.miny) * random_y;
        mapped_z[i] = sub_range.minz + (sub_range.maxz - sub_range.minz) * random_z;
        mapped_t[i] = sub_range.mint + (sub_range.maxt - sub_range.mint) * random_t;
        mapped_i[i] = int_dist(gen);
    }

    std::string filename = file_path + "compressed_point_cloud_" + std::to_string(file_id) + ".ply";

    {
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Error: Unable to open file " << filename << " for writing." << std::endl;
            return;
        }

        file << "ply\n"
             << "format ascii 1.0\n"
             << "element vertex 1000000\n"
             << "property float x\n"
             << "property float y\n"
             << "property float z\n"
             << "property float time\n"
             << "property float intensity\n"
             << "end_header\n";
    }

    {
        std::ofstream file(filename, std::ios::app);
        if (!file.is_open()) {
            std::cerr << "Error: Unable to open file " << filename << " for appending." << std::endl;
            return;
        }

        for (size_t i = 0; i < n; ++i) {
            file << std::fixed << std::setprecision(7)
                 << mapped_x[i] << " "
                 << mapped_y[i] << " "
                 << mapped_z[i] << " "
                 << mapped_t[i] << " "
                 << mapped_i[i] << "\n";
        }
    }

    std::cout << "complete:" <<std::setprecision(3)<< float(count++)/all<<std::endl;
}

int main() {
    int total_files = 140*150/100;
    all = total_files;
    boost::asio::thread_pool pool(10);

    for (int file_id = 1; file_id <= total_files; ++file_id) {
        boost::asio::post(pool, [file_id]() {
            write_file(file_id);
        });
    }

    pool.join();

    return 0;
}
