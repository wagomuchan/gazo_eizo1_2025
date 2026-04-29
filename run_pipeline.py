import subprocess
import os
import sys

# -----------------------------------------------------------------------------
# 設定
# このセクションの値を変更することで、生成結果を調整できます。
# -----------------------------------------------------------------------------
# grouping プログラム用のパラメータ
SA_HIGHT = 0.5                   # 高さの許容誤差 (メートル)
MIN_POINTS_TO_DELETE = 25        # この点数以下の塊はノイズとして除去
MAX_POINTS_FOR_DELAUNAY = 10000   # この点数以上の建物はドロネーメッシュ化
MAX_BUILDING_LENGTH = 70.0      # この幅・奥行き(メートル)以上の建物はドロネーメッシュ化
GROUND_JUDGE_MIN_PTS = 200      # 地面判定（高速道路等）を疑い始める点数
GROUND_JUDGE_COEF = 3.0         # 地面判定の係数（(幅+奥行) > 係数 * sqrt(点数) なら地面）

# 入力ファイルと最終出力ファイル
FINAL_VRML_FILE = "final_model.wrl"
# -----------------------------------------------------------------------------

# --- 各プログラムの実行ファイル名 ---
# Windows環境なので .exe を付けています
GROUPING_EXE = './grouping.exe'
BOXAPPRO_EXE = './hnk_boxappro.exe'
BOXVRML_MAKER_EXE = './hnk_boxvrml_maker2.exe'
DELAUNAY_SCRIPT = 'hnk_delaunay.py'

# --- 処理中に生成される中間ファイル名 ---
POINT_FINAL_DAT = 'point_final.dat'
BOX_DATA_TXT = 'box_data.txt'
BOXES_WRL = 'boxes.wrl'
MESH_WRL = 'mesh.wrl'


def compile_cpp(source_file, output_exe):
    """C++ソースファイルをコンパイルする（更新が必要な場合のみ）"""
    needs_compile = False
    if not os.path.exists(output_exe):
        needs_compile = True
    else:
        # ソースの方が新しい場合は再コンパイル
        if os.path.getmtime(source_file) > os.path.getmtime(output_exe):
            needs_compile = True
            print(f"--- ソースが更新されています。再コンパイル: {source_file} ---")

    if needs_compile:
        print(f"--- コンパイル中: {source_file} -> {output_exe} ---")
        output_name = os.path.splitext(output_exe)[0]  # 拡張子を除いた名前 (e.g., ./grouping)

        # ファイルに応じてコンパイルコマンドを決定
        if "dat_saisyuukeitai" in source_file:
            command = ['g++', '-std=c++20', source_file, '-o', output_name]
        elif "hnk_boxappro" in source_file:
            command = ['g++', '-O2', source_file, '-o', output_name]
        elif "hnk_boxvrml_maker2" in source_file:
            command = ['g++', '-O2', '-std=c++17', source_file, '-o', output_name]
        else:
            print(f"エラー: 不明なソースファイルです: {source_file}")
            sys.exit(1)
        
        try:
            result = subprocess.run(command, check=True, capture_output=True, text=True, encoding='utf-8')
            if result.stderr:
                print(f"コンパイル中に警告が出ました:\n{result.stderr}")
            print("コンパイル成功。")
        except subprocess.CalledProcessError as e:
            print(f"コンパイルエラー: {source_file}")
            print(f"コマンド: {' '.join(e.cmd)}")
            print(f"エラー出力:\n{e.stderr}")
            sys.exit(1)
    else:
        print(f"--- {output_exe} は最新です。コンパイルをスキップします。 ---")

def run_command(command, step_name, input_text=None, show_output=False):
    """コマンドを実行し、進捗を表示する"""
    print(f"--- ステップ開始: {step_name} ---")
    try:
        result = subprocess.run(
            command, 
            input=input_text, 
            check=True, 
            capture_output=True, 
            text=True,
            encoding='utf-8'
        )
        # 実行結果（標準出力）が長くなることがあるので、ここでは表示しない
        # 詳細に見たい場合は下の行のコメントを外してください
        # print(f"標準出力:\n{result.stdout}")
        if show_output and result.stdout:
            print(f"{result.stdout}")
        if result.stderr:
            print(f"標準エラー:\n{result.stderr}")
        print(f"--- ステップ完了: {step_name} ---\n")
    except FileNotFoundError:
        print(f"エラー: コマンドが見つかりません: {command[0]}")
        print("コンパイルが正しく行われているか、g++へのパスが通っているか確認してください。")
        sys.exit(1)
    except subprocess.CalledProcessError as e:
        print(f"エラー: {step_name} の実行に失敗しました。")
        print(f"コマンド: {' '.join(e.cmd)}")
        print(f"リターンコード: {e.returncode}")
        print(f"標準出力:\n{e.stdout}")
        print(f"標準エラー:\n{e.stderr}")
        sys.exit(1)

def count_lines(filename):
    """ファイルの行数をカウントする（空行を除く）"""
    if not os.path.exists(filename):
        return 0
    count = 0
    with open(filename, 'r', encoding='utf-8', errors='ignore') as f:
        for line in f:
            if line.strip():
                count += 1
    return count

def evaluate_reduction_rate(input_file, mesh_point_file, box_file):
    """データ削減率を評価して表示する"""
    print("--- データ削減率の評価 ---")
    
    # 1. 入力点の数
    n_input = count_lines(input_file)
    
    # 2. 中間ファイルの内訳を解析
    # point_final.dat には「メッシュになる点(judge<=0)」と「Boxになる点(judge>0)」が混在しています。
    # 評価としては、Boxになった点は「削除された」とみなすべきなので、区別してカウントします。
    n_mesh_kept = 0      # 地面や複雑な建物（残る点）
    n_box_removed = 0    # Box化された建物（本来は消える点）

    if os.path.exists(mesh_point_file):
        with open(mesh_point_file, 'r', encoding='utf-8', errors='ignore') as f:
            for line in f:
                parts = line.split()
                if len(parts) >= 4:
                    # 4列目が judge (0:地面, <0:複雑建物, >0:Box建物)
                    judge = float(parts[3])
                    if judge > 0:
                        n_box_removed += 1
                    else:
                        n_mesh_kept += 1
    
    # 3. Boxの数
    n_boxes = count_lines(box_file)
    
    # 4. 係数 (Box 1つ = 点 2.33個分)
    # 導出: Point(x,y,z)=3パラメータ, Box(cx,cy,theta,zmin,zmax,lenV,lenH)=7パラメータ
    # Coef = 7 / 3 ≒ 2.333...
    COEF_BOX_TO_POINT = 7.0 / 3.0
    
    # 換算点数
    # Box化された点の代わりに、Boxの情報量を加算します
    n_equivalent = n_mesh_kept + (n_boxes * COEF_BOX_TO_POINT)
    
    if n_input == 0:
        print("入力データが空のため評価できません。")
        return None

    reduction_rate = (1.0 - (n_equivalent / n_input)) * 100.0
    
    print(f"入力点数 (Original): {n_input:,}")
    print(f"--------------------------------------------------")
    print(f"中間ファイルの全点数: {n_mesh_kept + n_box_removed:,}")
    print(f"  - メッシュ採用点  : {n_mesh_kept:,} (地面 + 複雑な建物 -> 残る)")
    print(f"  - Box化対象点     : {n_box_removed:,} (単純な建物 -> Boxへ置換)")
    print(f"--------------------------------------------------")
    print(f"出力Box数          : {n_boxes:,}")
    print(f"Boxの点換算係数    : {COEF_BOX_TO_POINT:.2f} (7パラメータ/3座標)")
    print(f"最終換算点数       : {n_equivalent:,.1f}")
    print(f"--------------------------------------------------")
    print(f"数学的データ削減率   : {reduction_rate:.2f} %")
    print(f"--------------------------------------------------\n")
    return (n_input, n_mesh_kept, n_box_removed, n_boxes, n_equivalent)

def main():
    """メインの処理パイプライン"""
    # 1. C++プログラムのコンパイル（必要であれば）
    print("ステップ1: C++プログラムのコンパイルチェック\n")
    compile_cpp('dat_saisyuukeitai.cpp', GROUPING_EXE)
    compile_cpp('hnk_boxappro.cpp', BOXAPPRO_EXE)
    compile_cpp('hnk_boxvrml_maker2.cpp', BOXVRML_MAKER_EXE)
    
    # 2. グループ化と振り分け
    print("\n--- パラメータ入力 (Enterキーでデフォルト値を使用) ---")
    in_sa = input(f"何メートルの誤差は許す？ [{SA_HIGHT}]: ") or str(SA_HIGHT)
    in_min = input(f"点の数が何個以下だったら消す？ [{MIN_POINTS_TO_DELETE}]: ") or str(MIN_POINTS_TO_DELETE)
    in_max_pts = input(f"点の数が何個以上だったらドロネーにする？ [{MAX_POINTS_FOR_DELAUNAY}]: ") or str(MAX_POINTS_FOR_DELAUNAY)
    in_max_len = input(f"建物の幅・奥行きが何メートル以上だったらドロネーにする？ [{MAX_BUILDING_LENGTH}]: ") or str(MAX_BUILDING_LENGTH)
    in_g_min = input(f"どれくらい点が多かったら地面かもって疑う？ [{GROUND_JUDGE_MIN_PTS}]: ") or str(GROUND_JUDGE_MIN_PTS)
    in_g_coef = input(f"xの幅とyの幅の合計が点の個数の平方根の何倍になったら地面にする？ [{GROUND_JUDGE_COEF}]: ") or str(GROUND_JUDGE_COEF)

    # 処理対象のセクションIDリスト
    target_sections = ["4641", "4640", "4631", "4630", "4621", "4620", "4611", "4610"]
    all_vrml_files = []

    # 全体集計用変数
    total_input = 0
    total_mesh_kept = 0
    total_box_removed = 0
    total_boxes = 0
    total_equivalent = 0.0

    for section in target_sections:
        in_filename = f"hantei_{section}.dat"
        if not os.path.exists(in_filename):
            print(f"警告: {in_filename} が見つかりません。スキップします。")
            continue

        print(f"\n=== セクション {section} の処理開始 ===")

        # 2. グループ化と振り分け
        grouping_input = (
            f"{in_sa}\n"
            f"{in_min}\n"
            f"{in_max_pts}\n"
            f"{in_max_len}\n"
        f"{in_g_min}\n"
        f"{in_g_coef}\n"
            f"{in_filename}\n"
        )
        run_command([GROUPING_EXE], f"グループ化 ({section})", input_text=grouping_input, show_output=True)

        # 3. 箱モデルの計算
        run_command([BOXAPPRO_EXE, POINT_FINAL_DAT, BOX_DATA_TXT], f"箱モデル計算 ({section})")

        # 4. 箱モデルのVRML化
        box_wrl = f"boxes_{section}.wrl"
        run_command([BOXVRML_MAKER_EXE, BOX_DATA_TXT, box_wrl], f"箱モデルVRML化 ({section})")
        all_vrml_files.append(box_wrl)

        # 5. メッシュモデルの生成
        mesh_wrl = f"mesh_{section}.wrl"
        run_command(['python', DELAUNAY_SCRIPT], f"メッシュモデル生成 ({section})", input_text=mesh_wrl)
        all_vrml_files.append(mesh_wrl)

        # 7. データ削減率の評価
        stats = evaluate_reduction_rate(in_filename, POINT_FINAL_DAT, BOX_DATA_TXT)
        if stats:
            total_input += stats[0]
            total_mesh_kept += stats[1]
            total_box_removed += stats[2]
            total_boxes += stats[3]
            total_equivalent += stats[4]

    # 6. 全VRMLファイルの結合
    print(f"--- ステップ開始: VRMLファイル結合 ---")
    try:
        with open(FINAL_VRML_FILE, 'w', encoding='utf-8') as outfile:
            outfile.write("#VRML V2.0 utf8\n")
            for vrml_file in all_vrml_files:
                if os.path.exists(vrml_file):
                    with open(vrml_file, 'r', encoding='utf-8') as infile:
                        for line in infile:
                            # ヘッダー行はスキップして結合
                            if "VRML V2.0" not in line:
                                outfile.write(line)
                    outfile.write("\n")
        print(f"{FINAL_VRML_FILE} を生成しました。")
        print(f"--- ステップ完了: VRMLファイル結合 ---\n")
    except Exception as e:
        print(f"エラー: ファイル結合中にエラーが発生しました: {e}")
        sys.exit(1)

    # 全体評価の表示
    if total_input > 0:
        total_reduction_rate = (1.0 - (total_equivalent / total_input)) * 100.0
        COEF_BOX_TO_POINT = 7.0 / 3.0
        
        print(f"=== 全セクション統合データ削減率 ===")
        print(f"総入力点数 (Original): {total_input:,}")
        print(f"--------------------------------------------------")
        print(f"中間ファイルの全点数: {total_mesh_kept + total_box_removed:,}")
        print(f"  - メッシュ採用点  : {total_mesh_kept:,} (地面 + 複雑な建物 -> 残る)")
        print(f"  - Box化対象点     : {total_box_removed:,} (単純な建物 -> Boxへ置換)")
        print(f"--------------------------------------------------")
        print(f"総出力Box数        : {total_boxes:,}")
        print(f"Boxの点換算係数    : {COEF_BOX_TO_POINT:.2f} (7パラメータ/3座標)")
        print(f"最終換算点数       : {total_equivalent:,.1f}")
        print(f"--------------------------------------------------")
        print(f"数学的データ削減率   : {total_reduction_rate:.2f} %")
        print(f"--------------------------------------------------\n")

    print("すべての処理が正常に完了しました！")

if __name__ == '__main__':
    main()
