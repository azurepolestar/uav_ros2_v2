import os
import shutil
import sys  # 引入 sys 模块来获取命令行参数
from datetime import datetime

def extract_files_from_show(start_num, end_num, root_dir="."):
    # 定义源文件所在的 ./show 目录
    show_dir = os.path.join(root_dir, "show")
    
    # 1. 获取当前时间并创建新文件夹名称 (格式: 年月日_时分秒_100-105)
    current_time = datetime.now().strftime("%Y%m%d_%H%M%S")
    new_dir_name = f"{current_time}_{start_num}-{end_num}"
    new_dir_path = os.path.join(root_dir, new_dir_name)
    
    # 定义需要处理的4个目标文件夹
    target_folders = ["basic_info", "depth_files", "img_files", "path_files"]
    
    # 检查 ./show 文件夹是否存在
    if not os.path.exists(show_dir):
        print(f"错误: 找不到 '{show_dir}' 文件夹，请检查路径是否正确。")
        return
        
    print(f"正在创建目标提取文件夹: {new_dir_path}")
    os.makedirs(new_dir_path, exist_ok=True)
    
    # 2. 遍历 ./show 下的 4 个文件夹，复制指定范围的文件
    for folder in target_folders:
        src_folder_path = os.path.join(show_dir, folder)
        
        # 检查子文件夹是否存在
        if not os.path.exists(src_folder_path):
            print(f"警告: 找不到源文件夹 '{src_folder_path}'，跳过该文件夹。")
            continue
            
        # 在新目录下创建对应的子文件夹
        dst_folder_path = os.path.join(new_dir_path, folder)
        os.makedirs(dst_folder_path, exist_ok=True)
        
        # 遍历该文件夹下的所有文件
        for file_name in os.listdir(src_folder_path):
            # 获取文件名（不含后缀）和后缀
            name_without_ext, ext = os.path.splitext(file_name)
            
            # 判断文件名是否为纯数字，并且在指定的闭区间内
            if name_without_ext.isdigit():
                file_num = int(name_without_ext)
                if start_num <= file_num <= end_num:
                    src_file = os.path.join(src_folder_path, file_name)
                    dst_file = os.path.join(dst_folder_path, file_name)
                    shutil.copy2(src_file, dst_file)
                    print(f"已复制: show/{folder}/{file_name} -> {new_dir_name}/{folder}/")

    # 3. 从 ./show 目录下复制额外的 txt 文件到新文件夹根目录
    txt_file_name = "lv2_debug_output.txt"
    src_txt_path = os.path.join(show_dir, txt_file_name)
    
    if os.path.exists(src_txt_path):
        dst_txt_path = os.path.join(new_dir_path, txt_file_name)
        shutil.copy2(src_txt_path, dst_txt_path)
        print(f"已复制独立文件: show/{txt_file_name} -> {new_dir_name}/")
    else:
        print(f"提示: 未在 ./show 目录下找到 {txt_file_name}")

    print("\n提取完成！")

# --- 命令行参数解析 ---
if __name__ == "__main__":
    # sys.argv 包含了命令行输入的参数：
    # sys.argv[0] 是脚本名 (extract.py)
    # sys.argv[1] 是第一个参数 (START)
    # sys.argv[2] 是第二个参数 (END)
    
    if len(sys.argv) < 3:
        print("错误: 缺少必要的参数！")
        print("使用方法: python3 extract.py <起始数字> <结束数字>")
        print("示例: python3 extract.py 100 105")
        sys.exit(1)

    try:
        # 从命令行获取参数并转换为整数
        START = int(sys.argv[1])
        END = int(sys.argv[2])
    except ValueError:
        print("错误: 参数必须是整数！")
        print("示例: python3 extract.py 100 105")
        sys.exit(1)
        
    # 执行脚本
    extract_files_from_show(START, END)
