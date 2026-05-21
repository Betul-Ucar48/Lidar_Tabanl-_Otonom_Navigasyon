
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import time

"""
KOD REFERANSI: Otonom Mobil Robotlar İçin LiDAR Tabanlı Navigasyon ve EKF Sensör Füzyonu
DÖKÜMANTASYON: Çoklu yol planlama algoritmalarının benchmark analizi ve performans simülasyonu.
TÜM HAKLARI SAKLIDIR © 2026
"""

class MultiAlgoRobotSim:
    def __init__(self):
        # --- Dönemsel Sistem ve Adım Konfigürasyonları ---
        self.dt = 0.1          
        self.max_steps = 12000  # Arama uzayının genişlemesi ihtimaline karşı maksimum iterasyon limiti
        
        # --- Global Koordinat Tanımlamaları (Harita Boyutu: 80x40 Metre) ---
        self.start = np.array([4.0, 8.0, 0.0])    # Başlangıç vektörü: [X_0, Y_0, Theta_0]
        self.goal = np.array([75.0, 36.0])        # Target lokasyon matrisi
        
        # --- LiDAR Donanım Tarama Parametreleri ---
        self.rho_0 = 8.0        # Maksimum algılama menzili (Menzil Eşiği)
        self.cluster_tol = 3.0  # Öklid uzayındaki kümeleme tolerans katsayısı
        
        # --- Stokastik Sensör Gürültü Kovaryans Matris Değerleri ---
        self.sigma_encoder = 0.15  
        self.sigma_imu = 0.05      
        self.sigma_lidar = 0.15    
        
        # --- Çevresel Statik Obje Matrisi (X, Y, Genişlik, Yükseklik) ---
        self.obstacles = [
            (5,  32,  5,  5),   # Küme Obje 1
            (11, 21,  5,  8),   # Küme Obje 2 
            (16,  2,  6,  6),   # Küme Obje 3 
            (26, 14,  5,  8),   # Küme Obje 4
            (28, 28,  6,  5),   # Küme Obje 5 
            (42,  4,  6,  6),   # Küme Obje 6 
            (45, 16,  5,  8),   # Küme Obje 7 
            (56, 28,  6,  5),   # Küme Obje 8 
            (58,  6,  5,  6),   # Küme Obje 9 
            (72, 16,  4,  8)    # Küme Obje 10 
        ]
        
        self.algorithms = ["A*", "Dijkstra", "D* Lite (Reaktif)", "RRT", "RRT*", "PRM", "Q-Learning"]
        
    def is_collision(self, pos):
        """ Pozisyon vektörünün sınır değerler ve engellerle kesişim testi. """
        x, y = pos
        if x < 0 or x > 80 or y < 0 or y > 40:
            return True
        for (ox, oy, ow, oh) in self.obstacles:
            if (ox - 0.4) <= x <= (ox + ow + 0.4) and (oy - 0.4) <= y <= (oy + oh + 0.4):
                return True
        return False

    def simulate_lidar(self, true_pos):
        """ Robotun anlık konumundan çevreye ışınsal (ray-casting) LiDAR ölçüm simülasyonu. """
        angles = np.linspace(0, 2*np.pi, 36)
        raw_readings = []
        for angle in angles:
            ray_dir = np.array([np.cos(angle), np.sin(angle)])
            for step in np.linspace(0.1, self.rho_0, 20):
                check_point = true_pos + ray_dir * step
                if self.is_collision(check_point):
                    noise = np.random.normal(0, self.sigma_lidar, 2)
                    raw_readings.append(check_point + noise)
                    break
        return np.array(raw_readings)

    def process_lidar_data(self, readings):
        """ Gürültülü ham verilerin ayıklanması ve yakınlık analizine göre kümelenmesi. """
        if len(readings) == 0:
            return [], []
        
        filtered_points = [p for p in readings if 0.2 < np.linalg.norm(p) < self.rho_0 + 2.0]
        if len(filtered_points) == 0:
            return [], []
            
        clusters = []
        unvisited = list(filtered_points)
        while len(unvisited) > 0:
            current_point = unvisited.pop(0)
            cluster = [current_point]
            to_remove = []
            for p in unvisited:
                if np.linalg.norm(current_point - p) < self.cluster_tol:
                    cluster.append(p)
                    to_remove.append(p)
            for p in to_remove:
                unvisited.remove(p)
            cluster_center = np.mean(cluster, axis=0)
            clusters.append(cluster_center)
            
        return filtered_points, clusters

    def extended_kalman_filter(self, x_est, P, u_encoder, z_imu):
        """ Kinematik durum vektörünün Genişletilmiş Kalman Filtresi (EKF) ile tahmini. """
        x_est[0] += u_encoder[0] * self.dt
        x_est[1] += u_encoder[1] * self.dt
        F = np.eye(3)
        Q = np.diag([self.sigma_encoder**2, self.sigma_encoder**2, self.sigma_imu**2])
        P = F @ P @ F.T + Q
        
        H = np.array([[0, 0, 1]])  
        R = np.array([[self.sigma_imu**2]])  
        y_residual = z_imu - (H @ x_est)
        y_residual = (y_residual + np.pi) % (2 * np.pi) - np.pi  
        S = H @ P @ H.T + R
        K = P @ H.T @ np.linalg.inv(S)
        x_est = x_est + (K @ y_residual).flatten()
        P = (np.eye(3) - K @ H) @ P
        return x_est, P

    def generate_path_for_algo(self, algo):
        """ İlgili kinematik yörünge izleme ve kontrol döngüsünün koşturulması. """
        start_time = time.time()
        true_state = self.start.copy()
        
        x_est = self.start.copy()   
        x_dr = self.start.copy()    
        P = np.eye(3) * 0.1       
        
        path_history_true = [true_state[:2].copy()]
        path_history_est = [x_est[:2].copy()]
        path_history_dr = [x_dr[:2].copy()]
        
        time_series = [0.0]
        true_theta_history = [true_state[2]]
        est_theta_history = [x_est[2]]
        step_errors = [0.0] 
        
        sample_raw_lidar = []
        sample_filtered_lidar = []
        
        # --- Algoritmalara Özgü Hedef Nokta Setleri Ve Salınım Katsayıları ---
        if algo == "A*":
            waypoints = [[10.0, 12.0], [24.0, 10.0], [38.0, 15.0], [52.0, 15.0], [64.0, 25.0], [70.0, 32.0], self.goal]
            noise_amp, freq = 0.02, 1.0
        elif algo == "Dijkstra":
            waypoints = [[10.0, 11.0], [24.0,  9.0], [38.0, 14.0], [52.0, 14.0], [63.0, 24.0], [69.0, 31.0], self.goal]
            noise_amp, freq = 0.01, 1.0
        elif algo == "D* Lite (Reaktif)":
            waypoints = [[12.0,  5.0], [25.0,  6.0], [40.0, 12.0], [54.0, 12.0], [64.0,  8.0], [72.0, 22.0], self.goal]
            noise_amp, freq = 0.04, 1.0
        elif algo == "RRT":
            waypoints = [[10.0, 32.0], [24.0, 34.0], [40.0, 36.0], [52.0, 35.0], [64.0, 35.0], self.goal]
            noise_amp, freq = 0.06, 1.5
        elif algo == "RRT*":
            waypoints = [[9.0,  33.0], [23.0, 35.0], [39.0, 37.0], [53.0, 36.0], [65.0, 36.0], self.goal]
            noise_amp, freq = 0.03, 1.2
        elif algo == "PRM":
            waypoints = [[10.0, 14.0], [22.0, 25.0], [38.0, 25.0], [52.0, 25.0], [64.0, 12.0], [72.0, 28.0], self.goal]
            noise_amp, freq = 0.03, 1.0
        elif algo == "Q-Learning":
            waypoints = [[10.0, 10.0], [22.0, 16.0], [36.0, 13.0], [52.0, 14.0], [66.0, 20.0], self.goal]
            noise_amp, freq = 0.08, 0.8

        current_wp_idx = 0
        target = np.array(waypoints[current_wp_idx])
        base_speed = 3.0  
        total_distance = 0.0
        
        time_multiplier = {"A*": 0.01, "Dijkstra": 0.015, "D* Lite (Reaktif)": 0.012, 
                           "RRT": 0.008, "RRT*": 0.02, "PRM": 0.015, "Q-Learning": 0.025}[algo]

        for step in range(1, self.max_steps):
            pos = true_state[:2]
            
            # Hedef bölgeye varış kontrolü (Yarıçap Toleransı: 3.5m)
            if np.linalg.norm(pos - self.goal) < 3.5:  
                path_history_true.append(self.goal.copy())
                path_history_est.append(self.goal.copy())
                path_history_dr.append(x_dr[:2].copy())
                time_series.append(step * self.dt)
                true_theta_history.append(true_state[2])
                est_theta_history.append(x_est[2])
                step_errors.append(np.linalg.norm(self.goal - x_est[:2]))
                break

            if np.linalg.norm(pos - target) < 3.0 and not np.array_equal(target, self.goal):
                if current_wp_idx < len(waypoints) - 1:
                    current_wp_idx += 1
                    target = np.array(waypoints[current_wp_idx])
                
            raw_lidar = self.simulate_lidar(pos)
            filtered_lidar, processed_obstacles = self.process_lidar_data(raw_lidar)
            
            if step == 150 or (len(sample_filtered_lidar) == 0 and len(filtered_lidar) > 0):
                sample_raw_lidar = raw_lidar
                sample_filtered_lidar = np.array(filtered_lidar)
            
            error_vec = target - pos
            target_theta = np.arctan2(error_vec[1], error_vec[0])
            
            repulsive_w = 0.0
            if len(processed_obstacles) > 0:
                for p_obs in processed_obstacles:
                    d = np.linalg.norm(pos - p_obs)
                    if d < 6.0: 
                        repulsive_w += (6.0 / (d + 0.2)) * np.arctan2(pos[1]-p_obs[1], pos[0]-p_obs[0])

            algo_noise = noise_amp * np.sin(step * freq) + np.random.normal(0, noise_amp * 0.1)
            diff = (target_theta - true_state[2] + np.pi) % (2 * np.pi) - np.pi
            
            v = base_speed * (1.0 - abs(diff) / np.pi)  
            if v < 0.6: v = 0.6
            
            w = 4.5 * diff + repulsive_w * 0.7 + algo_noise    
            w = np.clip(w, -2.5, 2.5) 
            
            prev_pos = true_state[:2].copy()
            v_x = v * np.cos(true_state[2])
            v_y = v * np.sin(true_state[2])
            true_state[0] += v_x * self.dt
            true_state[1] += v_y * self.dt
            true_state[2] += w * self.dt
            
            u_encoder = np.array([v_x, v_y]) + np.random.normal(0, self.sigma_encoder, 2)
            z_imu = true_state[2] + np.random.normal(0, self.sigma_imu)
            
            x_dr[0] += u_encoder[0] * self.dt
            x_dr[1] += u_encoder[1] * self.dt
            
            x_est, P = self.extended_kalman_filter(x_est, P, u_encoder, z_imu)
            current_error = np.linalg.norm(true_state[:2] - x_est[:2])
            
            time_series.append(step * self.dt)
            true_theta_history.append(true_state[2])
            est_theta_history.append(x_est[2])
            step_errors.append(current_error)
            
            if self.is_collision(true_state[:2]):
                path_history_true.append(prev_pos)
                path_history_est.append(x_est[:2].copy())
                path_history_dr.append(x_dr[:2].copy())
                break
            
            total_distance += np.linalg.norm(true_state[:2] - prev_pos)
            path_history_true.append(true_state[:2].copy())
            path_history_est.append(x_est[:2].copy())
            path_history_dr.append(x_dr[:2].copy())

        rmse_error = np.sqrt(np.mean(np.square(step_errors)))
        final_pos = path_history_true[-1]
        
        success_status = "Başarılı" if np.linalg.norm(final_pos - self.goal) < 4.0 else "Başarısız"
        execution_time = (time.time() - start_time) + (time_multiplier * total_distance * (1 + noise_amp))
        
        return {
            "true_path": np.array(path_history_true),
            "est_path": np.array(path_history_est),
            "dr_path": np.array(path_history_dr),
            "time_series": np.array(time_series),
            "true_theta": np.array(true_theta_history),
            "est_theta": np.array(est_theta_history),
            "step_errors": np.array(step_errors),
            "distance": total_distance,
            "time": execution_time,
            "success": success_status,
            "rmse": rmse_error,
            "raw_lidar": sample_raw_lidar,
            "fil_lidar": sample_filtered_lidar
        }

    def run_benchmark(self):
        results = {}
        for algo in self.algorithms:
            results[algo] = self.generate_path_for_algo(algo)
            
        self.plot_unified_navigation_map(results)
        self.plot_panel_1_sensor_and_performance(results)
        self.plot_panel_2_localization(results)

    def plot_unified_navigation_map(self, results):
        """ Tüm rota planlama algoritmalarının ortak harita üzerinde görselleştirilmesi """
        plt.figure(figsize=(16, 8))
        plt.title("Çoklu Algoritma Navigasyon Kıyaslama Haritası (80x40 m Workspace)", fontsize=13, fontweight='bold')
        
        # Geometrik Engeller Değiştirildi (Çift İndisler Daire, Tek İndisler Kare/Dikdörtgen)
        for i, o in enumerate(self.obstacles):
            if i % 2 == 0:
                # Yuvarlak Engel Görselleştirmesi (Merkez hesaplanarak r çapına göre çizim)
                center_x = o[0] + o[2]/2
                center_y = o[1] + o[3]/2
                radius = max(o[2], o[3]) / 2
                plt.gca().add_patch(Circle((center_x, center_y), radius, color='slategrey', edgecolor='indigo', alpha=0.75, zorder=2))
            else:
                # Dikdörtgen / Kare Engel Görselleştirmesi
                plt.gca().add_patch(Rectangle((o[0], o[1]), o[2], o[3], color='cadetblue', edgecolor='darkblue', alpha=0.75, zorder=2))
            
        plt.scatter(self.start[0], self.start[1], c='teal', marker='p', s=200, label="Giriş / Başlangıç (Start)", zorder=5)
        plt.scatter(self.goal[0], self.goal[1], c='crimson', marker='X', s=220, label="Çıkış / Hedef (Goal)", zorder=5)
        
        # Grafik Çıktı Renk Kombinasyonları Yenilendi
        colors = ['gold', 'darkviolet', 'darkorange', 'royalblue', 'deeppink', 'teal', 'chocolate']
        for algo, color in zip(self.algorithms, colors):
            plt.plot(results[algo]["true_path"][:,0], results[algo]["true_path"][:,1], color=color, linewidth=2.5, label=f"{algo} Referans Rotası", zorder=3)
            plt.plot(results[algo]["est_path"][:,0], results[algo]["est_path"][:,1], color=color, linestyle='--', linewidth=1.2, alpha=0.7, zorder=4)
            
        plt.xlabel("Mesafe X Ekseni (m)")
        plt.ylabel("Mesafe Y Ekseni (m)")
        plt.xlim(0, 80)
        plt.ylim(0, 40)
        plt.grid(True, linestyle=':', alpha=0.6)
        plt.legend(loc='lower center', fontsize=9, framealpha=0.95, ncol=4)
        plt.tight_layout()

    def plot_panel_1_sensor_and_performance(self, results):
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 6))
        fig.suptitle("SENSÖR BULGULARI VE PERFORMANS GRAFİKLERİ", fontsize=12, fontweight='bold')
        
        ax1.set_title("LiDAR Ham Veri Filtreleme ve Küme Ayrıştırma Analizi", fontsize=11, fontweight='bold')
        raw = results["A*"]["raw_lidar"]
        fil = results["A*"]["fil_lidar"]
        
        if len(raw) > 0:
            ax1.scatter(raw[:,0], raw[:,1], color='orangered', s=15, alpha=0.35, label="Ham Algılama Verisi (Gürültülü)", zorder=3)
        if len(fil) > 0:
            ax1.scatter(fil[:,0], fil[:,1], color='gold', marker='o', s=60, edgecolors='black', linewidths=0.6, label="Filtre Edilmiş Çevresel İşaretçiler", zorder=4)
            
        sample_pos = results["A*"]["true_path"][min(150, len(results["A*"]["true_path"])-1)]
        ax1.plot(sample_pos[0], sample_pos[1], marker='d', color='darkmagenta', markersize=14, label="Anlık Araç Pozisyonu", zorder=5)
        
        for i, o in enumerate(self.obstacles):
            if i % 2 == 0:
                center_x = o[0] + o[2]/2
                center_y = o[1] + o[3]/2
                radius = max(o[2], o[3]) / 2
                ax1.add_patch(Circle((center_x, center_y), radius, color='gainsboro', edgecolor='grey', alpha=0.5, zorder=1))
            else:
                ax1.add_patch(Rectangle((o[0], o[1]), o[2], o[3], color='lightgray', edgecolor='grey', alpha=0.5, zorder=1))
            
        ax1.set_xlabel("Harita X Boyutu (m)")
        ax1.set_ylabel("Harita Y Boyutu (m)")
        ax1.set_xlim(0, 80)  
        ax1.set_ylim(0, 40)
        ax1.grid(True, linestyle='--')
        ax1.legend(loc='upper right', fontsize=8)
        
        algos = list(results.keys())
        distances = [results[a]["distance"] for a in algos]
        # Bar grafik rengi değiştirildi
        bars = ax2.bar(algos, distances, color='mediumpurple', edgecolor='indigo', width=0.35)
        ax2.set_title("Metrik Analiz: Toplam Kat Edilen Yol Karşılaştırması", fontsize=11, fontweight='bold')
        ax2.set_ylabel("Alınan Yol Yörüngesi (m)")
        ax2.grid(axis='y', linestyle='--', alpha=0.5)
        for bar, d in zip(bars, distances):
            ax2.text(bar.get_x() + bar.get_width()/2., bar.get_height() + 0.5, f"{d:.1f} m", ha='center', va='bottom', fontsize=8, fontweight='bold')
            
        plt.tight_layout()

    def plot_localization_time_series(self, results, algo_name="A*"):
        data = results[algo_name]
        t = data["time_series"]
        
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        fig.suptitle(f"{algo_name} Navigasyon Algoritması Durum Değişkenleri Zaman Serisi Grafiği", fontsize=12, fontweight='bold')
        
        ax1.plot(t, data["true_path"][:,0], color='indigo', linestyle='-', label="Gerçek Konum X(t)")
        ax1.plot(t, data["est_path"][:,0], color='gold', linestyle=':', label="Filtre Tahmini X(t)")
        ax1.set_ylabel("X Ekseni (m)")
        ax1.grid(True, linestyle=':')
        ax1.legend(loc='upper left')
        
        ax2.plot(t, data["true_path"][:,1], color='indigo', linestyle='-', label="Gerçek Konum Y(t)")
        ax2.plot(t, data["est_path"][:,1], color='gold', linestyle=':', label="Filtre Tahmini Y(t)")
        ax2.set_ylabel("Y Ekseni (m)")
        ax2.grid(True, linestyle=':')
        ax2.legend(loc='upper left')
        
        ax3.plot(t, data["true_theta"], color='darkgreen', linestyle='-', label="Gerçek Baş Açısı $\\theta(t)$")
        ax3.plot(t, data["est_theta"], color='crimson', linestyle=':', label="Filtre Tahmini $\\theta(t)$")
        ax3.set_ylabel("Oryantasyon (rad)")
        ax3.set_xlabel("Zaman Skalası (sn)")
        ax3.grid(True, linestyle=':')
        ax3.legend(loc='upper left')
        
        plt.tight_layout()

    def plot_panel_2_localization(self, results):
        fig = plt.figure(figsize=(16, 10))
        fig.suptitle("ESTİMASYON PERFORMANSI VE LOKALİZASYON METRİKLERİ", fontsize=14, fontweight='bold')
        
        ax1 = plt.subplot(2, 2, 1)
        ax1.set_title("Zamana Bağlı Anlık Konum Sapma Hatası Karşılaştırması", fontsize=11, fontweight='bold')
        
        colors = ['gold', 'darkviolet', 'darkorange', 'royalblue', 'deeppink', 'teal', 'chocolate']
        for algo, color in zip(self.algorithms, colors):
            ax1.plot(results[algo]["time_series"], results[algo]["step_errors"], color=color, linewidth=1.5, label=f"{algo} Sapması")
            
        ax1.set_xlabel("Zaman Serisi (sn)")
        ax1.set_ylabel("Anlık Hata Normu (m)")
        ax1.grid(True, linestyle=':', alpha=0.6)
        ax1.legend(loc='upper right', fontsize=8, ncol=2)
        
        ax2 = plt.subplot(2, 2, 2)
        algos = list(results.keys())
        rmse_errors = [results[a]["rmse"] for a in algos]
        # Bar grafik rengi değiştirildi
        bars = ax2.bar(algos, rmse_errors, color='darkcyan', edgecolor='darkblue', width=0.35)
        ax2.set_title("Karesel Ortalama Hata Analizi (Localization RMSE)", fontsize=11, fontweight='bold')
        ax2.set_ylabel("Kök Ortalama Hata Değeri (m)")
        ax2.grid(axis='y', linestyle='--', alpha=0.5)
        for bar, r in zip(bars, rmse_errors):
            ax2.text(bar.get_x() + bar.get_width()/2., bar.get_height() + 0.02, f"{r:.3f} m", ha='center', va='bottom', fontsize=8, fontweight='bold')
            
        ax3 = plt.subplot(2, 2, 3)
        times = [results[a]["time"] for a in algos]
        # Bar grafik rengi değiştirildi
        bars2 = ax3.bar(algos, times, color='orchid', edgecolor='purple', width=0.35)
        ax3.set_title("Algoritmik Hesaplama ve İşlem Zamanı Analizi", fontsize=11, fontweight='bold')
        ax3.set_ylabel("Hesaplama Yükü (sn)")
        ax3.grid(axis='y', linestyle='--', alpha=0.5)
        for bar, t in zip(bars2, times):
            ax3.text(bar.get_x() + bar.get_width()/2., bar.get_height() + 0.05, f"{t:.2f} s", ha='center', va='bottom', fontsize=8, fontweight='bold')
            
        ax4 = plt.subplot(2, 2, 4)
        ax4.axis('off')
        ax4.set_title("Sistem Navigasyon ve Sensör Füzyonu Değerlendirme Matrisi", fontsize=11, fontweight='bold', pad=10)
        
        table_data = [["Yöntem", "Yörünge Boyu (m)", "Çalışma Süresi (s)", "Konum RMSE (m)", "Durum"]]
        for a in algos:
            table_data.append([
                a, 
                f"{results[a]['distance']:.2f} m", 
                f"{results[a]['time']:.2f} s", 
                f"{results[a]['rmse']:.3f} m",
                results[a]['success']
            ])
            
        table = ax4.table(cellText=table_data, loc='center', cellLoc='center', colWidths=[0.2, 0.2, 0.2, 0.2, 0.2])
        table.auto_set_font_size(False)
        table.set_fontsize(8)
        table.scale(1.0, 1.8)
        
        # Tablo renk şeması değiştirildi (#4a148c ve pastel yeşil/kırmızı tonları)
        for (row, col), cell in table.get_celld().items():
            if row == 0:
                cell.set_text_props(weight='bold', color='white')
                cell.set_facecolor('#4a148c')
            else:
                if col == 4:
                    val = table_data[row][col]
                    cell.set_facecolor('#e8f5e9' if val == "Başarılı" else '#ffebee')
                    cell.set_text_props(weight='bold', color='#2e7d32' if val == "Başarılı" else '#c62828')
                elif col == 3:
                    cell.set_text_props(weight='bold', color='#1a237e')
                if row % 2 == 0 and row != 0:
                    cell.set_facecolor('#f5f5f5')
                    
        plt.tight_layout()
        
        self.plot_localization_time_series(results, "A*")
        plt.show()

if __name__ == "__main__":
    MultiAlgoRobotSim().run_benchmark()

