#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from aruco_msgs.msg import ArucoMarker, ArucoMarkers
import numpy as np
import os
from datetime import datetime
from example_interfaces.srv import SetBool
from aruco_msgs.srv import FixMarkerById
import tkinter as tk
from threading import Thread


class SimpleMarkerPose(Node):
    def __init__(self):
        super().__init__('simple_marker_pose')
        
        # Позиции и повороты
        self.marker_positions = {}
        self.rotations = {}
        self.visible_markers = []
        
        # Последняя записанная метка
        self.last_saved_id = None
        self.last_saved_position = None
        self.last_saved_rotation = None
        
        # Для переключения меток
        self.current_index = 0
        
        # Список уже записанных меток
        self.used_markers = set()
        
        # Файл для записи
        self.save_file = os.path.expanduser('~/marker_measurements.txt')
        
        self.sub = self.create_subscription(
            ArucoMarkers,
            '/aruco/markers',
            self.callback,
            10
        )
        
        # Клиенты сервисов
        self.fix_marker_client = self.create_client(
            SetBool,
            '/aruco_analyzer/fix_current_marker'
        )
        
        self.fix_marker_by_id_client = self.create_client(
            FixMarkerById,
            '/aruco_analyzer/fix_marker_by_id'
        )
        
        self.get_logger().info(f'Сохраняю в: {self.save_file}')

    def callback(self, msg):
        self.marker_positions.clear()
        self.rotations.clear()
        self.visible_markers = []
        
        for marker in msg.markers:
            marker_id = marker.id
            self.visible_markers.append(marker_id)
            self.marker_positions[marker_id] = (
                marker.pose.position.x,
                marker.pose.position.y,
                marker.pose.position.z
            )
            self.rotations[marker_id] = (
                marker.pose.orientation.x,
                marker.pose.orientation.y,
                marker.pose.orientation.z,
                marker.pose.orientation.w
            )

    def fix_nearest_marker(self):
        request = SetBool.Request()
        request.data = True
        future = self.fix_marker_client.call_async(request)
        future.add_done_callback(self._fix_nearest_callback)

    def _fix_nearest_callback(self, future):
        response = future.result()
        if response.success:
            fixed_id = int(response.message) if response.message.isdigit() else None
            self.last_fixed_id = fixed_id  # ← ЗАПОМИНАЕМ
            self.get_logger().info(f'✓ Метка {response.message} зафиксирована')

    def fix_marker_by_id(self, marker_id):
        request = FixMarkerById.Request()
        request.marker_id = marker_id
        future = self.fix_marker_by_id_client.call_async(request)
        future.add_done_callback(self._fix_by_id_callback)

    def _fix_by_id_callback(self, future):
        response = future.result()
        if response.success:
            # Извлекаем ID из сообщения (например "Fixed on marker ID: 5")
            import re
            match = re.search(r'\d+', response.message)
            if match:
                self.last_fixed_id = int(match.group())  # ← ЗАПОМИНАЕМ
            self.get_logger().info(f'✓ {response.message}')

    def release_marker(self):
        request = SetBool.Request()
        request.data = False
        future = self.fix_marker_client.call_async(request)
        future.add_done_callback(self._release_callback)

    def _release_callback(self, future):
        response = future.result()
        if response.success:
            self.get_logger().info('✓ Фиксация сброшена')

    def save_marker(self, marker_id):
        if marker_id not in self.marker_positions:
            return False, f"Метка {marker_id} не видна"
        
        current_pos = self.marker_positions[marker_id]
        current_rot = self.rotations[marker_id]
        
        if self.last_saved_id is None:
            rel_pos = current_pos
            rel_rot = current_rot
            reference_text = "абсолютные"
        else:
            rel_pos = self._subtract_vectors(current_pos, self.last_saved_position)
            rel_rot = self._get_relative_rotation(current_rot, self.last_saved_rotation)
            reference_text = f"относительно {self.last_saved_id}"
        
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        line = (
            f"[{timestamp}] "
            f"ID:{marker_id} | "
            f"X:{rel_pos[0]:+.3f} Y:{rel_pos[1]:+.3f} Z:{rel_pos[2]:+.3f} | "
            f"QX:{rel_rot[0]:+.3f} QY:{rel_rot[1]:+.3f} QZ:{rel_rot[2]:+.3f} QW:{rel_rot[3]:+.3f} | "
            f"({reference_text})\n"
        )
        
        with open(self.save_file, 'a') as f:
            f.write(line)
        
        # Запоминаем что записали
        self.used_markers.add(marker_id)
        self.last_saved_id = marker_id
        self.last_saved_position = current_pos
        self.last_saved_rotation = current_rot
        
        self.get_logger().info(f'✓ Сохранено: ID:{marker_id} {reference_text}')
        return True, f"ID:{marker_id} сохранена"

    def _subtract_vectors(self, v1, v2):
        return (v1[0]-v2[0], v1[1]-v2[1], v1[2]-v2[2])

    def _get_relative_rotation(self, q_target, q_ref):
        q_ref_inv = (-q_ref[0], -q_ref[1], -q_ref[2], q_ref[3])
        x1, y1, z1, w1 = q_ref_inv
        x2, y2, z2, w2 = q_target
        return (
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2
        )

    def get_available_markers(self):
        """Возвращает только НЕ записанные метки"""
        return [m for m in self.visible_markers if m not in self.used_markers]

    def get_visible_markers(self):
        return self.visible_markers
    
    def get_used_markers(self):
        return list(self.used_markers)
    
    def reset_used_markers(self):
        self.used_markers.clear()
        self.current_index = 0
        
    def get_fixed_marker(self):
        """Возвращает ID зафиксированной метки или None"""
        return self.last_fixed_id


class MegaSimpleUI:
    def __init__(self, node):
        self.node = node
        
        self.root = tk.Tk()
        self.root.title("ArUco Control")
        self.root.geometry("350x400")
        
        # Заголовок
        title = tk.Label(self.root, text="УПРАВЛЕНИЕ МЕТКАМИ", font=("Arial", 12, "bold"))
        title.pack(pady=5)
        
        # Фрейм для кнопок
        btn_frame = tk.Frame(self.root)
        btn_frame.pack(fill="x", padx=10, pady=5)
        
        tk.Button(btn_frame, text="1. ЗАФИКСИРОВАТЬ БЛИЖАЙШУЮ",
                 command=self.fix_nearest, bg="#4CAF50", fg="white",
                 height=2, font=("Arial", 10)).pack(fill="x", pady=3)
        
        tk.Button(btn_frame, text="2. СМЕНИТЬ МЕТКУ",
                 command=self.switch_marker, bg="#2196F3", fg="white",
                 height=2, font=("Arial", 10)).pack(fill="x", pady=3)
        
        tk.Button(btn_frame, text="3. ЗАПИСАТЬ",
                 command=self.save_current, bg="#FF9800", fg="white",
                 height=2, font=("Arial", 10)).pack(fill="x", pady=3)
        
        tk.Button(btn_frame, text="4. СБРОСИТЬ ФИКСАЦИЮ",
                 command=self.release_fix, bg="#f44336", fg="white",
                 height=2, font=("Arial", 10)).pack(fill="x", pady=3)
        
        tk.Button(btn_frame, text="5. СБРОСИТЬ СПИСОК ЗАПИСАННЫХ",
                 command=self.reset_used, bg="#9E9E9E", fg="white",
                 height=2, font=("Arial", 10)).pack(fill="x", pady=3)
        
        # Статус
        self.status = tk.Label(self.root, text="Ожидание...", 
                               font=("Arial", 10), fg="blue", wraplength=300)
        self.status.pack(pady=10)
        
        # Индикатор записи (большой)
        self.save_indicator = tk.Label(self.root, text="", 
                                       font=("Arial", 14, "bold"))
        self.save_indicator.pack(pady=5)
        
        # Инфо панель
        info_frame = tk.LabelFrame(self.root, text="Информация", padx=5, pady=5)
        info_frame.pack(fill="both", padx=10, pady=5, expand=True)
        
        self.visible_label = tk.Label(info_frame, text="Видимые: -", font=("Arial", 9))
        self.visible_label.pack(anchor="w")
        
        self.available_label = tk.Label(info_frame, text="Доступные: -", font=("Arial", 9))
        self.available_label.pack(anchor="w")
        
        self.used_label = tk.Label(info_frame, text="Записаны: -", font=("Arial", 9))
        self.used_label.pack(anchor="w")
        
        self.update_loop()

    def update_loop(self):
        """Обновляет информацию"""
        visible = self.node.get_visible_markers()
        available = self.node.get_available_markers()
        used = self.node.get_used_markers()
        
        self.visible_label.config(text=f"Видимые: {visible if visible else 'нет'}")
        self.available_label.config(text=f"Доступные: {available if available else 'нет'}")
        self.used_label.config(text=f"Записаны: {used if used else 'нет'}")
        
        self.root.after(500, self.update_loop)

    def fix_nearest(self):
        self.node.fix_nearest_marker()
        self.status.config(text="✓ Команда отправлена: зафиксировать ближайшую", fg="green")
        self.root.after(2000, lambda: self.status.config(text="Готов", fg="blue"))

    def switch_marker(self):
        markers = self.node.get_available_markers()
        
        if not markers:
            self.status.config(text="✗ Нет доступных меток! Все записаны.", fg="red")
            self.save_indicator.config(text="", fg="black")
            return
        
        if self.node.current_index >= len(markers):
            self.node.current_index = 0
        
        next_id = markers[self.node.current_index]
        self.node.current_index = (self.node.current_index + 1) % len(markers)
        
        self.node.fix_marker_by_id(next_id)
        self.status.config(text=f"✓ Выбрана метка ID:{next_id}", fg="green")
        self.root.after(2000, lambda: self.status.config(text="Готов", fg="blue"))

    def save_current(self):
        # Получаем ID зафиксированной метки
        fixed_id = self.node.get_fixed_marker()
        
        if fixed_id is None:
            self.status.config(text="✗ Нет зафиксированной метки!", fg="red")
            self.save_indicator.config(text="❌ СНАЧАЛА ЗАФИКСИРУЙТЕ", fg="red")
            return
        
        # Проверяем что метка видна
        if fixed_id not in self.node.get_visible_markers():
            self.status.config(text=f"✗ Метка {fixed_id} не видна!", fg="red")
            self.save_indicator.config(text="❌ МЕТКА НЕ ВИДНА", fg="red")
            return
        
        # Проверяем не записана ли уже
        if fixed_id in self.node.used_markers:
            self.status.config(text=f"✗ Метка {fixed_id} уже записана!", fg="red")
            self.save_indicator.config(text=f"❌ ID {fixed_id} УЖЕ ЗАПИСАНА", fg="red")
            return
        
        # Сохраняем именно зафиксированную метку
        success, msg = self.node.save_marker(fixed_id)
        
        if success:
            self.status.config(text=f"✓ {msg}", fg="green")
            self.save_indicator.config(text=f"✅ СОХРАНЕНО: ID {fixed_id}", fg="green")
        else:
            self.status.config(text=f"✗ {msg}", fg="red")
            self.save_indicator.config(text="❌ ОШИБКА", fg="red")

    def release_fix(self):
        self.node.release_marker()
        self.status.config(text="✓ Фиксация сброшена", fg="green")
        self.root.after(2000, lambda: self.status.config(text="Готов", fg="blue"))

    def reset_used(self):
        self.node.reset_used_markers()
        self.save_indicator.config(text="")
        self.status.config(text="✓ Список записанных меток очищен", fg="green")
        self.root.after(2000, lambda: self.status.config(text="Готов", fg="blue"))

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = SimpleMarkerPose()
    
    # Запускаем ROS2 в отдельном потоке
    spin_thread = Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    
    # Запускаем UI
    ui = MegaSimpleUI(node)
    ui.run()
    
    rclpy.shutdown()


if __name__ == '__main__':
    main()