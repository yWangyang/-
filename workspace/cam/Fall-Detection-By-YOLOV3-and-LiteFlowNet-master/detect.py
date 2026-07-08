import argparse
from sys import platform

# 导入自定义的目标检测模型、数据集加载和工具函数
from models import * # 需要在 models.py 中设置 ONNX_EXPORT
from utils.datasets import *
from utils.utils import *

# 导入 LiteFlowNet 光流网络及其批处理评估函数
from LiteFlowNet.run import Network, batch_estimate


def detect(save_img=False):
    # 1. 参数与基本变量初始化
    # 如果要导出为 ONNX 格式，使用固定的尺寸，否则使用命令行指定的尺寸
    img_size = (320, 192) if ONNX_EXPORT else opt.img_size  
    out, source, weights, half, view_img, save_txt = opt.output, opt.source, opt.weights, opt.half, opt.view_img, opt.save_txt
    
    # 判断输入源是否为实时流（摄像头、RTSP/HTTP流或文本列表）
    webcam = source == '0' or source.startswith('rtsp') or source.startswith('http') or source.endswith('.txt')

    # 选择计算设备（CPU 或 GPU）
    device = torch_utils.select_device(device='cpu' if ONNX_EXPORT else opt.device)
    
    # 清理并重建输出文件夹
    if os.path.exists(out):
        shutil.rmtree(out)  # 删除旧的输出文件夹
    os.makedirs(out)        # 创建新的输出文件夹

    # 2. 初始化模型
    # 初始化并加载 LiteFlowNet 权重（用于光流计算）
    LiteFlowNet = Network()
    LiteFlowNet.load_state_dict(torch.load(opt.LiteFlowNet_weights))
    LiteFlowNet.to(device).eval()

    # 初始化 Darknet 网络（YOLOv3模型架构）
    model = Darknet(opt.cfg, img_size)

    # 加载 YOLOv3 目标检测权重
    attempt_download(weights)
    if weights.endswith('.pt'):  # PyTorch 格式模型权重
        model.load_state_dict(torch.load(weights, map_location=device)['model'])
    else:  # Darknet 官方格式权重 (.weights)
        load_darknet_weights(model, weights)

    # 二阶段分类器开关（此代码中默认关闭）
    classify = False
    if classify:
        modelc = torch_utils.load_classifier(name='resnet101', n=2)  # 初始化二级分类器
        modelc.load_state_dict(torch.load('weights/resnet101.pt', map_location=device)['model'])  # 加载分类权重
        modelc.to(device).eval()

    # 将目标检测模型设置为评估（推理）模式
    model.to(device).eval()

    # 3. ONNX 模型导出逻辑（如果开启了 ONNX_EXPORT 标记）
    if ONNX_EXPORT:
        model.fuse() # 融合 Conv2d + BatchNorm2d 提升推理速度
        img = torch.zeros((1, 3) + img_size)  # 构造一个全零的虚拟输入张量 (1, 3, 320, 192)
        torch.onnx.export(model, img, 'weights/export.onnx', verbose=False, opset_version=10)

        # 验证导出的 ONNX 模型
        import onnx
        model = onnx.load('weights/export.onnx')  # 加载 ONNX 模型
        onnx.checker.check_model(model)           # 检查模型 IR 结构是否完好
        print(onnx.helper.printable_graph(model.graph))  # 打印可视化图形结构
        return

    # 4. 半精度推理设置（FP16，仅在 GPU 上支持）
    half = half and device.type != 'cpu'  
    if half:
        model.half()

    # 5. 设置数据加载器 (DataLoader)
    vid_path, vid_writer = None, None
    if webcam:
        view_img = True
        torch.backends.cudnn.benchmark = True  # 对固定输入大小的推理进行加速
        dataset = LoadStreams(source, img_size=img_size, half=half)
    else:
        save_img = True
        dataset = LoadImages(source, img_size=img_size, half=half)

    # 加载类别名称以及为每个类别随机生成画框的颜色
    names = load_classes(opt.names)
    colors = [[random.randint(0, 255) for _ in range(3)] for _ in range(len(names))]

    # 6. 开始循环处理视频/图片序列
    t0 = time.time()
    flowcount = 0 # 用于跳过首帧，因为光流计算需要两帧数据
    for path, img, im0s, vid_cap in dataset:
        t = time.time()

        # 图像预处理：转换为 PyTorch Tensor 并送入对应设备
        img = torch.from_numpy(img).to(device)
        if img.ndimension() == 3:
            img = img.unsqueeze(0) # 增加 batch 维度

        # 光流需要前一帧。第一帧时只记录，不进行后续处理
        if flowcount == 0 :
            lastimg = img
            lastshow = im0s
            flowcount = 1
            continue

        # 计算检测：使用前一帧画面提取目标框
        pred = model(lastimg)[0]

        # 计算光流：将前一帧与当前帧在通道维度(dim=1)拼接，送入光流模型
        flows_esti = torch.cat([lastimg, img], 1)
        wholeflows = batch_estimate(flows_esti, LiteFlowNet)

        if opt.half:
            pred = pred.float()

        # 对目标检测结果应用非极大值抑制 (NMS)，过滤重叠框
        pred = non_max_suppression(pred, opt.conf_thres, opt.iou_thres, classes=opt.classes, agnostic=opt.agnostic_nms)

        # 应用二次分类器（此处跳过）
        if classify:
            pred = apply_classifier(pred, modelc, img, im0s)

        # 7. 处理检测到的目标并判断是否跌倒
        for i, det in enumerate(pred):  # 遍历每张图像的检测结果
            if webcam:  # 实时流支持 batch_size >= 1
                p, s, im0 = path[i], '%g: ' % i, im0s[i]
            else:
                p, s, im0 = path, '', lastshow

            save_path = str(Path(out) / Path(p).name)
            s += '%gx%g ' % img.shape[2:]  # 拼接日志打印字符串
            
            if det is not None and len(det):
                # 统计检测到的类别数量
                for c in det[:, -1].unique():
                    if c != 0: # 0 通常在 COCO 数据集中代表 'person' (人)
                        continue
                    n = (det[:, -1] == c).sum()  
                    s += '%g %ss, ' % (n, names[int(c)])  

                # 遍历检测到的每一个具体目标
                for *xyxy, conf, cls in det:
                    if cls != 0: # 过滤非人类目标，只关注人
                        continue

                    # 限制边界框坐标在 0 到 512 像素范围内
                    xmin, ymin, xmax, ymax = max(int(xyxy[0]), 0), max(int(xyxy[1]), 0), min(int(xyxy[2]), 512), min(int(xyxy[3]), 512)
                    
                    # 提取该人所在区域的光流向量
                    flows = wholeflows[0, :, :, :].permute(1, 2, 0) # 转换维度为 (H, W, 2)
                    person_H, person_W = ymax - ymin, xmax - xmin
                    box_ratio = person_H / person_W # 计算边界框的宽高比 (高/宽)

                    # 截取当前人的局部光流数据
                    person_flows = flows[ymin:ymax, xmin:xmax, :]
                    u = person_flows[:, :, 0].cpu().numpy() # 水平方向速度
                    v = person_flows[:, :, 1].cpu().numpy() # 垂直方向速度

                    # 计算光流矢量的模长（运动幅度）并归一化
                    rad = np.sqrt(np.square(u) + np.square(v))
                    rad_max = np.max(rad)
                    epsilon = 1e-5
                    u = u / (rad_max + epsilon)
                    v = v / (rad_max + epsilon)
                    rad = np.sqrt(np.square(u) + np.square(v))

                    # 计算运动的方向角（弧度）
                    radis = torch.from_numpy(np.arctan2(-v, -u))
                    
                    # 定义“向下运动”的角度区间 (大约在 -130° 到 -45° 之间，代表向下落)
                    left_radis = -130 * np.pi / 180
                    right_radis = -45 * np.pi / 180
                    
                    # 统计局部区域内运动方向处于向下区间的像素点个数
                    downnum = (radis[(radis > left_radis) & (radis < right_radis)]).numel()
                    total_num = radis.numel()
                    downpixel_ratio = downnum / total_num # 计算向下运动的像素占比

                    person_flows_mean = rad.mean()

                    # 8. 核心跌倒逻辑判定
                    # 判定条件：
                    # 1. box_ratio < 1.8：身体扁平化，高度变低，宽度变宽（人躺倒了）
                    # 2. downpixel_ratio > 0.7：该区域内超过 70% 的像素在向下运动
                    if  box_ratio < 1.8 and downpixel_ratio > 0.7 :
                        label = 'fall down'
                        color = [0, 0, 255] # 红色警告框
                    else :
                        label = 'normal'
                        color = [0, 255, 0] # 绿色正常框

                    # 将检测框和标签绘制到图像上
                    plot_one_box(xyxy, im0, label=label, color=color)

            # 更新“上一帧”的数据，供下一轮循环对比使用
            lastimg = img
            lastshow = im0s

            # 打印当前帧处理时间
            print('%sDone. (%.3fs)' % (s, time.time() - t))

            # 9. 实时界面显示
            if view_img:
                cv2.imshow(p, im0)
                if cv2.waitKey(1) == ord('q'):  # 按 'q' 键退出
                    raise StopIteration

            # 10. 保存处理后的图像或视频
            if save_img:
                if dataset.mode == 'images':
                    cv2.imwrite(save_path, im0)
                else: # 视频模式
                    if vid_path != save_path:  # 遇到新视频时，初始化 VideoWriter
                        vid_path = save_path
                        if isinstance(vid_writer, cv2.VideoWriter):
                            vid_writer.release()  # 释放上一个视频写入器

                        fps = vid_cap.get(cv2.CAP_PROP_FPS)
                        w = int(vid_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                        h = int(vid_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                        vid_writer = cv2.VideoWriter(save_path, cv2.VideoWriter_fourcc(*opt.fourcc), fps, (w, h))
                    vid_writer.write(im0)

    # 11. 善后处理
    if save_txt or save_img:
        print('Results saved to %s' % os.getcwd() + os.sep + out)
        if platform == 'darwin':  # 如果是 MacOS 系统，自动打开输出结果
            os.system('open ' + out + ' ' + save_path)

    print('Done. (%.3fs)' % (time.time() - t0))


if __name__ == '__main__':
    # 命令行参数解析器设置
    parser = argparse.ArgumentParser()
    parser.add_argument('--cfg', type=str, default='cfg/yolov3.cfg', help='*.cfg path')
    parser.add_argument('--names', type=str, default='data/coco.names', help='*.names path')
    parser.add_argument('--weights', type=str, default='weights/yolov3.pt', help='path to weights file')
    parser.add_argument('--source', type=str, default='data/samples/falldown.avi', help='source')  # 输入源，0代表网络摄像头
    parser.add_argument('--output', type=str, default='output', help='output folder')  # 输出保存文件夹
    parser.add_argument('--img-size', type=int, default=512, help='inference size (pixels)') # 推理图片尺寸
    parser.add_argument('--conf-thres', type=float, default=0.3, help='object confidence threshold') # 置信度阈值
    parser.add_argument('--iou-thres', type=float, default=0.5, help='IOU threshold for NMS') # 重叠框过滤阈值
    parser.add_argument('--fourcc', type=str, default='mp4v', help='output video codec (verify ffmpeg support)') # 视频编码格式
    parser.add_argument('--half', action='store_true', help='half precision FP16 inference') # 是否开启半精度加速
    parser.add_argument('--device', default='', help='device id (i.e. 0 or 0,1) or cpu') # 计算设备选择
    parser.add_argument('--view-img', action='store_true', default=True, help='display results') # 是否实时弹出窗口显示结果
    parser.add_argument('--save-txt', action='store_true', help='save results to *.txt') # 是否将检测结果保存为文本
    parser.add_argument('--classes', nargs='+', type=int, help='filter by class') # 过滤指定类别
    parser.add_argument('--agnostic-nms', action='store_true', help='class-agnostic NMS') # 跨类别的非极大值抑制
    parser.add_argument('--LiteFlowNet_weights', type=str, default='weights/LiteFlowNet.pt', help='path to LiteFlowNet weights') # 光流模型权重路径
    opt = parser.parse_args()
    print(opt)

    # 禁用梯度计算（推理阶段不需要反向传播，节约显存和算力）
    with torch.no_grad():
        detect()