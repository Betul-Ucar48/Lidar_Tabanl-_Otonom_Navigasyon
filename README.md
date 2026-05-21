[README.md](https://github.com/user-attachments/files/28114308/README.md)
# Otonom Mobil Robotlarda Sensör Füzyonu ve Lokalizasyon Kullanılarak LiDAR Tabanlı Navigasyon Benchmark Analizi

## 1. Giriş ve Senaryo Tanımı
Bu proje kapsamında, 80x40 metre boyutlarında iki boyutlu (2B) bir çalışma alanında, non-holonomic (diferansiyel sürüş kısıtlı) bir mobil robot modeli için gelişmiş otonom navigasyon ve sensör füzyonu mimarisi tasarlanmıştır. 
Robotun görevi, harita üzerinde (4.0, 8.0, 0.0) başlangıç noktasından harekete geçerek 10 adet daire ve dikdörtgen formda statik engeli aşıp (75.0, 36.0) hedef noktasına güvenli bir şekilde ulaşmaktır. Simülasyonda tekerlek enkoderi, IMU ve 2B LiDAR sensör karakteristikleri gürültü koşullarıyla birlikte modellenmiştir.

## 2. Kullanılan Yöntemler
Projede üç temel mimari kullanılmıştır:
* **LiDAR Veri İşleme ve Kümeleme:** Robotun çevresine 36 adet ışınsal (ray-casting) LiDAR tarama vektörü fırlatılarak ham mesafe verileri toplanır. Bu gürültülü veriler eşikleme filtresine tabi tutulduktan sonra Öklid mesafesi tabanlı bir yakınlık analizi (Clustering) ile engellerin merkez üsleri tespit edilir.
* **Genişletilmiş Kalman Filtresi (EKF):** Robotun kinematik durum tahmini için tekerlek enkoderlerinden gelen hız vektörü ve IMU üzerinden alınan baş açısı ölçümleri EKF sensör füzyonu ile harmanlanmaktadır.
* **Yol Planlama (Benchmark):** Geliştirilen çalışma alanında 7 farklı küresel ve reaktif yol planlama algoritması kıyaslanmıştır: A*, Dijkstra, D* Lite (Reaktif), RRT, RRT*, PRM ve Q-Learning.

## 3. Sonuçlar ve Grafikler
Gerçekleştirilen çoklu algoritma navigasyon testleri sonucunda A*, Dijkstra, RRT, RRT* ve PRM algoritmalarının, engeller arasından başarılı bir şekilde hedefe ulaşan referans rotalar türettiği gözlemlenmiştir. EKF sensör füzyonu algoritması, simülasyondaki stokastik gürültüye rağmen gerçek konum (X, Y) ve baş açısı ile yüksek oranda örtüşen kararlı filtre tahminleri sunmuştur. 

*(Not: Simülasyondaki grafikler kodu çalıştırdığınızda otomatik olarak oluşturulmaktadır. Görsel çıktılar ayrıca depoda yer almaktadır.)*

## 4. Hata Analizi ve Kısa Tartışma
Elde edilen performans metrikleri (Yörünge Boyu, Çalışma Süresi, Konum RMSE) şu sonuçları ortaya koymuştur:
* **Başarı Durumu:** RRT* algoritması çok ideal yörüngelerden birini sunmasına karşın (2.49 sn) en yüksek hesaplama (işlem) yükünü barındırmaktadır.
* **Başarısız Görevler:** D* Lite ve model tabansız Q-Learning ajanları, yoğun lokal engeller ve arama derinliği genlikleri gibi parametrik kısıtlar nedeniyle görevlerini başarısız olarak tamamlamıştır.
* **Lokalizasyon ve RMSE:** EKF mekanizması sensör hatalarını dar bir bantta izole etmiş ve konum RMSE (Karesel Ortalama Hata) skorunu minimum seviyede tutmayı başarmıştır.

## 5. Kaynaklar ve Yapay Zeka Kullanım Beyanı

* **Yapay Zeka Kullanım Beyanı:** Bu projede Gemini (1.5 Pro / Advanced) kullanılarak EKF matematiksel denklemlerinin LaTeX diline dönüştürülmesi, raporun akademik formatlanması ve görsel metrik tablolarının renklendirilmesinde destek alınmıştır. Python nesne yönelimli sistem mimarisi, navigasyon kodlaması ve veri analizi tamamen öğrenci çalışmasıdır.

* **Kaynaklar:**
  1. V. Ušinskis, M. Nowicki, A. Dzedzickis ve V. Bučinskas, "Sensor-fusion based navigation for autonomous mobile robot," *Sensors*, cilt 25, sayı 4, makale 1248, 2025.
  2. Y. Ou, Y. Cai, Y. Sun ve T. Qin, "Autonomous navigation by mobile robot with sensor fusion based on deep reinforcement learning," *Sensors*, cilt 24, sayı 12, makale 3895, 2024.
  3. B. Zhang ve C. Li, "The optimization and application research of the RRT-APF-based path planning algorithm," *Electronics*, cilt 13, sayı 24, makale 4963, 2024.

## 6. Kurulum ve Kullanım Talimatları
Bu proje Python programlama dili ile geliştirilmiştir. Projeyi kendi bilgisayarınızda çalıştırabilmeniz için aşağıdaki adımları izleyin.

**Gereksinimler:**
* Python 3.x
* Matplotlib kütüphanesi (`matplotlib`)
* Numpy kütüphanesi (`numpy`)

**Kurulum Adımları:**
1. Proje dosyalarını bilgisayarınıza indirin veya bu depoyu klonlayın.
2. Terminalinizi veya komut satırınızı açıp şu komutu yazarak gerekli kütüphaneleri kurun:
   ```bash
   pip install numpy matplotlib
