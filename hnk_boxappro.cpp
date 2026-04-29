// Kamikawa 2025/12/19
// hnk_boxappro.cpp
// 入力:  x y z code   (code=0: ground, code>=1: building id)
// 出力: 1行=1建物
//   center_x center_y theta(rad, 0..pi/2) z_min z_max length_vertical length_horizontal
//
// 使い方:
//   g++ -O2 hnk_boxappro.cpp -o hnk_boxappro
//   ./hnk_boxappro input.txt output.txt

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

struct XY {
    double x, y;
    int ix, iy; // 1m格子用（丸め）
};
struct BuildingAcc {
    std::vector<XY> pts;
    double zmax = -std::numeric_limits<double>::infinity();
};

static inline uint64_t packKey(int ix, int iy) {
    uint32_t ux = static_cast<uint32_t>(ix);
    uint32_t uy = static_cast<uint32_t>(iy);
    return (static_cast<uint64_t>(ux) << 32) | static_cast<uint64_t>(uy);
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <input.txt> <output.txt>\n";
        return 1;
    }
    const std::string in_path = argv[1];
    const std::string out_path = argv[2];
    //パラメータ！
    const double ANGLE_STEP = M_PI / 180.0; // 1度刻み（例: 0.5度なら M_PI/360）
    const int    GROUND_SEARCH_R = 30;      // 建物から最近傍地面を探す最大半径（m）
    const bool   ROUND_TO_GRID = true;      // (x,y) を1m格子に丸めて探索する

    std::ifstream ifs(in_path);
    if (!ifs) {
        std::cerr << "Failed to open input: " << in_path << "\n";
        return 1;
    }

    std::unordered_map<uint64_t, double> groundZ;
    groundZ.reserve(200000);

    // buildings: id -> accumulator
    std::unordered_map<int, BuildingAcc> buildings;
    buildings.reserve(10000);

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        double x, y, z;
        int code;
        if (!(iss >> x >> y >> z >> code)) continue;

        int ix = ROUND_TO_GRID ? static_cast<int>(std::llround(x)) : static_cast<int>(std::floor(x));
        int iy = ROUND_TO_GRID ? static_cast<int>(std::llround(y)) : static_cast<int>(std::floor(y));

        if (code == 0) {
            uint64_t k = packKey(ix, iy);
            auto it = groundZ.find(k);
            if (it == groundZ.end()) groundZ.emplace(k, z);
            else it->second = std::min(it->second, z);
        } else if (code > 0) {
            auto& b = buildings[code];
            b.pts.push_back(XY{x, y, ix, iy});
            if (z > b.zmax) b.zmax = z;
        }
    }

    if (buildings.empty()) {
        std::cerr << "No buildings found.\n";
        return 1;
    }

    // 建物IDをソートして安定出力
    std::vector<int> ids;
    ids.reserve(buildings.size());
    for (auto& kv : buildings) ids.push_back(kv.first);
    std::sort(ids.begin(), ids.end());

    std::ofstream ofs(out_path);
    if (!ofs) {
        std::cerr << "Failed to open output: " << out_path << "\n";
        return 1;
    }
    ofs << std::fixed << std::setprecision(6);

    // 各建物ごとに直方体近似
    for (int id : ids) {
        const auto& b = buildings[id];
        const auto& pts = b.pts;

        const double z_max = b.zmax;
        
        // 建物周辺の地面候補のz座標を格納する
        std::vector<double> ground_candidates;
        
        if (!groundZ.empty()) {
            for (const auto& p : pts) {
                for (int r = 0; r <= GROUND_SEARCH_R; ++r) {
                    bool found_in_ring = false;

                    for (int dy = -r; dy <= r; ++dy) {
                        int y1 = p.iy + dy;
                        int x1 = p.ix - r;
                        int x2 = p.ix + r;

                        {
                            uint64_t k = packKey(x1, y1);
                            auto it = groundZ.find(k);
                            if (it != groundZ.end()) {
                                ground_candidates.push_back(it->second);
                                found_in_ring = true;
                            }
                        }
            
                        if (r != 0) {
                            uint64_t k = packKey(x2, y1);
                            auto it = groundZ.find(k);
                            if (it != groundZ.end()) {
                                ground_candidates.push_back(it->second);
                                found_in_ring = true;
                            }
                        }
                    }
                    if (r != 0) {
                        for (int dx = -r+1; dx <= r-1; ++dx) {
                            int x1 = p.ix + dx;
                            int y1 = p.iy - r;
                            int y2 = p.iy + r;

                            {
                                uint64_t k = packKey(x1, y1);
                                auto it = groundZ.find(k);
                                if (it != groundZ.end()) {
                                    ground_candidates.push_back(it->second);
                                    found_in_ring = true;
                                }
                            }
                            
                            {
                                uint64_t k = packKey(x1, y2);
                                auto it = groundZ.find(k);
                                if (it != groundZ.end()) {
                                    ground_candidates.push_back(it->second);
                                    found_in_ring = true;
                                }
                            }
                        }
                    }

                    // この半径で地面が見つかったら、候補を追加して次の建物点へ
                    if (found_in_ring) break;
                }
            }
        }

        // 候補の中から最小のzをz_minとする
        double z_min = std::numeric_limits<double>::quiet_NaN();
        if (!ground_candidates.empty()) {
            z_min = *std::min_element(ground_candidates.begin(), ground_candidates.end());
        }

        // 回転させて総当たり
        double best_theta = 0.0;
        double best_minx = 0, best_maxx = 0, best_miny = 0, best_maxy = 0;
        double best_area = std::numeric_limits<double>::infinity();

        for (double theta = 0.0; theta <= M_PI_2 + 1e-12; theta += ANGLE_STEP) {
            double c = std::cos(theta);
            double s = std::sin(theta);
            double minx = std::numeric_limits<double>::infinity();
            double maxx = -std::numeric_limits<double>::infinity();
            double miny = std::numeric_limits<double>::infinity();
            double maxy = -std::numeric_limits<double>::infinity();

            for (const auto& p : pts) {
                double xp = p.x * c + p.y * s;
                double yp = -p.x * s + p.y * c;
                minx = std::min(minx, xp);
                maxx = std::max(maxx, xp);
                miny = std::min(miny, yp);
                maxy = std::max(maxy, yp);
            }

            double w = (maxx - minx);
            double h = (maxy - miny);
            double area = w * h;

            if (area < best_area) {
                best_area = area;
                best_theta = theta;
                best_minx = minx; best_maxx = maxx;
                best_miny = miny; best_maxy = maxy;
            }
        }

        // 中心座標
        double cxp = 0.5 * (best_minx + best_maxx);
        double cyp = 0.5 * (best_miny + best_maxy);

        double c = std::cos(best_theta);
        double s = std::sin(best_theta);

        double center_x = cxp * c - cyp * s;
        double center_y = cxp * s + cyp * c;

        double length_horizontal = (best_maxx - best_minx); // x方向
        double length_vertical   = (best_maxy - best_miny); // y方向

        // 出力：1行=1建物
        ofs << center_x << " " << center_y << " "
            << best_theta << " "
            << z_min << " " << z_max << " "
            << length_vertical << " " << length_horizontal
            << "\n";
    }

    return 0;
}
