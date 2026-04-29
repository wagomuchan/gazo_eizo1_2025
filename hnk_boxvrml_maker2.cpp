// hnk_boxvrml_maker.cpp
// 入力:  center_x center_y theta z_min z_max length_vertical length_horizontal
// 出力: VRML(.wrl) で Box を並べる
//
// 使い方:
//   g++ -O2 -std=c++17 hnk_boxvrml_maker2.cpp -o hnk_boxvrml_maker2
//   ./hnk_boxvrml_maker2 input_boxes.txt output.wrl

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

struct BoxRow {
    double cx, cy;      // 元平面の中心 (x,y)
    double theta;       // 0..pi/2
    double zmin, zmax;  // 高さ
    double lenV;        // 縦（元の回転座標系y'方向）
    double lenH;        // 横（元の回転座標系x'方向）
};

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <input.txt> <output.wrl>\n";
        return 1;
    }
    const std::string in_path  = argv[1];
    const std::string out_path = argv[2];

    std::ifstream ifs(in_path);
    if (!ifs) {
        std::cerr << "Failed to open input: " << in_path << "\n";
        return 1;
    }

    std::vector<BoxRow> rows;
    rows.reserve(10000);

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);

        BoxRow r;
        if (!(iss >> r.cx >> r.cy >> r.theta >> r.zmin >> r.zmax >> r.lenV >> r.lenH)) continue;
        rows.push_back(r);
    }

    if (rows.empty()) {
        std::cerr << "No valid rows found.\n";
        return 1;
    }

    std::ofstream ofs(out_path);
    if (!ofs) {
        std::cerr << "Failed to open output: " << out_path << "\n";
        return 1;
    }

    ofs << "#VRML V2.0 utf8\n";
    ofs << std::fixed << std::setprecision(6);

    // VRMLのルートに直接Transformノードを並べる
    for (size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];

        // Z-up のまま出力 (ドロネーデータに合わせる)
        double sizeX  = std::max(0.1, r.lenH);
        double sizeY  = std::max(0.1, r.lenV);
        double sizeZ  = std::max(0.1, r.zmax - r.zmin); // Z軸が高さ

        double tx = r.cx;
        double ty = r.cy;
        double tz = 0.5 * (r.zmin + r.zmax);     // 高さ中心

        double theta = r.theta;

        ofs << "Transform {\n";
        ofs << "  translation " << tx << " " << ty << " " << tz << "\n";
        ofs << "  rotation 0 0 1 " << theta << "\n"; // Z軸周りに回転
        ofs << "  children [\n";
        ofs << "    Shape {\n";
        ofs << "      appearance Appearance {\n";
        ofs << "        material Material { diffuseColor 0.75 0.75 0.75 }\n";
        ofs << "      }\n";
        ofs << "      geometry Box { size " << sizeX << " " << sizeY << " " << sizeZ << " }\n";
        ofs << "    }\n";
        ofs << "  ]\n";
        ofs << "}\n";
    }

    return 0;
}
