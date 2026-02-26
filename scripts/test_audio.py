#!/usr/bin/env python3
"""
语音命令测试工具 - 根据 yuyin.md 协议
通过简单的命令发布 ROS2 消息到 /agent/pubcmd 话题
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys
import time


class AudioCommandTester(Node):
    """语音命令测试器"""
    
    def __init__(self):
        super().__init__('audio_command_tester')
        
        # 创建发布器
        self.cmd_publisher = self.create_publisher(String, '/agent/pubcmd', 10)
        # 创建 switch 发布器
        self.switch_publisher = self.create_publisher(String, '/agent/switch', 10)
        
        # 创建订阅器监听反馈
        self.nav_point_sub = self.create_subscription(
            String,
            '/agent/nav_point',
            self.nav_point_callback,
            10
        )
        
        self.cur_position_sub = self.create_subscription(
            String,
            '/agent/cur_position',
            self.cur_position_callback,
            10
        )
        
        # 等待发布器准备就绪
        time.sleep(0.5)
        
        self.get_logger().info("✅ 语音命令测试器初始化完成")
        self.get_logger().info("📡 发布话题: /agent/pubcmd, /agent/switch")
        self.get_logger().info("📡 监听话题: /agent/nav_point, /agent/cur_position")
        
        # 命令映射表（根据 yuyin.md）
        self.command_map = {
            # 运动控制命令
            "stop": ("stop", "停止导航"),
            "forward": ("forward", "前进"),
            "backward": ("backward", "后退"),
            "left": ("left", "向左移动"),
            "right": ("right", "向右移动"),
            "turnleft": ("turnleft", "向左转动"),
            "turnright": ("turnright", "向右转动"),
            
            # 导航目标命令
            "goto_toilet": ("goto_toilet", "前往厕所"),
            "toilet": ("goto_toilet", "前往厕所"),
            "goto_elevator": ("goto_elevator", "前往电梯间"),
            "elevator": ("goto_elevator", "前往电梯间"),
            "goto_xuting": ("goto_xuting", "前往序厅"),
            "xuting": ("goto_xuting", "前往序厅"),
            "goto_speech_station": ("goto_speech_station", "前往语音大模型展台"),
            "speech": ("goto_speech_station", "前往语音大模型展台"),
            "goto_agent_station": ("goto_agent_station", "前往智能体体验区"),
            "agent": ("goto_agent_station", "前往智能体体验区"),
            "goto_junchen_station": ("goto_junchen_station", "观看君臣视频"),
            "junchen": ("goto_junchen_station", "观看君臣视频"),
            "goto_security_station": ("goto_security_station", "前往安全治理平台"),
            "security": ("goto_security_station", "前往安全治理平台"),
            "goto_underwater_station": ("goto_underwater_station", "前往水下平台"),
            "underwater": ("goto_underwater_station", "前往水下平台"),
            "goto_riverside_station": ("goto_riverside_station", "前往江景平台"),
            "riverside": ("goto_riverside_station", "前往江景平台"),
            
            # B楼层测试点
            "goto_b_floor_point4": ("goto_b_floor_point4", "前往1楼层电梯间目标点4（缓冲组）"),
            "b4": ("goto_b_floor_point4", "前往1楼层电梯间目标点4（缓冲组）"),
            "goto_a_floor_point1": ("goto_a_floor_point1", "前往A楼层测试点1"),
            "a1": ("goto_a_floor_point1", "前往A楼层测试点1"),
            
            # 切图测试
            "test_switch": ("test_switch", "测试切图流程 (包含切图+电梯模式)"),
            "ts": ("test_switch", "测试切图流程 (包含切图+电梯模式)"),
            
            # 导航控制命令
            "start_guiding": ("start_guiding", "开始导航"),
            "start": ("start_guiding", "开始导航"),
            "continue_guiding": ("continue_guiding", "继续导航"),
            "continue": ("continue_guiding", "继续导航"),
            
            # 查询命令
            "where": ("where", "查询当前位置"),
        }
    
    def nav_point_callback(self, msg: String):
        """接收 nav_point 消息"""
        self.get_logger().info(f"📍 收到 nav_point: {msg.data}")
    
    def cur_position_callback(self, msg: String):
        """接收 cur_position 消息"""
        self.get_logger().info(f"📍 收到 cur_position: {msg.data}")
    
    def send_command(self, cmd: str) -> bool:
        """发送命令"""
        try:
            msg = String()
            msg.data = cmd
            self.cmd_publisher.publish(msg)
            self.get_logger().info(f"📤 发送命令: {cmd}")
            return True
        except Exception as e:
            self.get_logger().error(f"❌ 发送命令失败: {e}")
            return False
            
    def send_switch_command(self, data: str = "True") -> bool:
        """发送切图命令到 /agent/switch"""
        try:
            msg = String()
            msg.data = data
            self.switch_publisher.publish(msg)
            self.get_logger().info(f"📤 发送切图命令: {data}")
            return True
        except Exception as e:
            self.get_logger().error(f"❌ 发送切图命令失败: {e}")
            return False
    
    def print_help(self):
        """打印帮助信息"""
        print("\n" + "="*70)
        print("🤖 语音命令测试器 - 命令列表（基于 yuyin.md）")
        print("="*70)
        
        print("\n📋 运动控制命令:")
        print("  stop           - 停止导航")
        print("  forward        - 前进")
        print("  backward       - 后退")
        print("  left           - 向左移动")
        print("  right          - 向右移动")
        print("  turnleft       - 向左转动")
        print("  turnright      - 向右转动")
        
        print("\n📋 导航目标命令:")
        print("  goto_toilet / toilet           - 前往厕所")
        print("  goto_elevator / elevator       - 前往电梯间")
        print("  goto_xuting / xuting           - 前往序厅")
        print("  goto_speech_station / speech   - 前往语音大模型展台")
        print("  goto_agent_station / agent     - 前往智能体体验区")
        print("  goto_junchen_station / junchen - 观看君臣视频")
        print("  goto_security_station / security - 前往安全治理平台")
        print("  goto_underwater_station / underwater - 前往水下平台")
        print("  goto_riverside_station / riverside - 前往江景平台")
        print("  goto_b_floor_point4 / b4 - 前往1楼层电梯间目标点4（缓冲组）")
        print("  goto_a_floor_point1 / a1 - 前往A楼层测试点1")
        
        print("\n📋 切图测试:")
        print("  test_switch / ts  - 测试切图流程 (发给 pubcmd)")
        print("  switch / sw       - 直接发送切图信号 (发给 /agent/switch)")

        print("\n📋 导航控制命令:")
        print("  start_guiding / start    - 开始导航")
        print("  continue_guiding / continue - 继续导航")
        
        print("\n📋 查询命令:")
        print("  where          - 查询当前位置")
        
        print("\n💡 特殊命令:")
        print("  help           - 显示此帮助信息")
        print("  quit / exit    - 退出程序")
        print("  test           - 运行测试序列")
        
        print("="*70 + "\n")
    
    def run_test_sequence(self):
        """运行测试序列"""
        print("\n🧪 开始运行测试序列...\n")
        
        test_cases = [
            ("forward", 3.0),
            ("stop", 1.0),
            ("turnleft", 3.0),
            ("stop", 1.0),
            ("where", 2.0),
        ]
        
        for cmd, wait_time in test_cases:
            if cmd in self.command_map:
                ros_cmd, desc = self.command_map[cmd]
                print(f"▶️  测试: {desc} ({cmd})")
                self.send_command(ros_cmd)
            else:
                print(f"▶️  发送命令: {cmd}")
                self.send_command(cmd)
            
            print(f"   ⏳ 等待 {wait_time} 秒...")
            time.sleep(wait_time)
            rclpy.spin_once(self, timeout_sec=0.1)
            print()
        
        print("✅ 测试序列完成\n")


def interactive_mode(tester: AudioCommandTester):
    """交互模式"""
    tester.print_help()
    
    print("🎮 进入交互模式 (输入 'help' 查看命令列表)")
    print("提示: 输入命令，按 Enter 发送\n")
    
    while rclpy.ok():
        try:
            # 读取用户输入
            user_input = input("📝 输入命令 > ").strip().lower()
            
            if not user_input:
                continue
            
            # 处理特殊命令
            if user_input in ['quit', 'exit', 'q']:
                print("👋 退出程序")
                break
            
            elif user_input == 'help':
                tester.print_help()
                continue
            
            elif user_input == 'test':
                tester.run_test_sequence()
                continue
            
            # 独立处理 switch 命令
            elif user_input in ['switch', 'sw']:
                 print("📋 直接发送切图信号")
                 tester.send_switch_command("True")
                 rclpy.spin_once(tester, timeout_sec=0.1)
                 continue

            # 查找命令映射
            if user_input in tester.command_map:
                ros_cmd, desc = tester.command_map[user_input]
                print(f"📋 {desc}")
                tester.send_command(ros_cmd)
            else:
                # 直接发送原始命令
                print(f"⚠️  未知命令，直接发送: {user_input}")
                tester.send_command(user_input)
            
            # 短暂自旋以接收反馈
            rclpy.spin_once(tester, timeout_sec=0.1)
            
        except KeyboardInterrupt:
            print("\n👋 收到中断信号，退出程序")
            break
        except EOFError:
            print("\n👋 退出程序")
            break
        except Exception as e:
            print(f"❌ 错误: {e}")


def batch_mode(tester: AudioCommandTester, commands: list):
    """批处理模式"""
    print(f"\n🚀 批处理模式 - 执行 {len(commands)} 个命令\n")
    
    for i, cmd in enumerate(commands, 1):
        cmd = cmd.lower()
        
        if cmd in tester.command_map:
            ros_cmd, desc = tester.command_map[cmd]
            print(f"[{i}/{len(commands)}] {desc}: {cmd}")
            tester.send_command(ros_cmd)
        else:
            print(f"[{i}/{len(commands)}] 发送命令: {cmd}")
            tester.send_command(cmd)
        
        # 给每个命令之间留出时间
        time.sleep(1.0)
        
        # 自旋以接收反馈
        rclpy.spin_once(tester, timeout_sec=0.1)
    
    print("\n✅ 批处理完成\n")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    # 创建测试节点
    tester = AudioCommandTester()
    
    try:
        # 检查命令行参数
        if len(sys.argv) > 1:
            # 批处理模式
            commands = sys.argv[1:]
            batch_mode(tester, commands)
        else:
            # 交互模式
            interactive_mode(tester)
    
    except KeyboardInterrupt:
        tester.get_logger().info("收到键盘中断")
    
    finally:
        # 清理
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
