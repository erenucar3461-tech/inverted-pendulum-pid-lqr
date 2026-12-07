# Ters Sarkaç Sistemi için LQR ve PID Kontrolcü Tasarımı (MATLAB)

Bu projede, doğrusal olmayan ve kararsız bir mekanik sistem olan **motorlu araba üzerinde ters sarkaç (Inverted Pendulum)** sisteminin durum-uzayı (State-Space) modeli çıkarılmış; **LQR (Linear Quadratic Regulator)** ve klasik **PID** kontrolcülerin dengeleme performansları MATLAB ortamında karşılaştırılmıştır.

## Sistem Parametreleri ve Modelleme
* **Araba Kütlesi ($M$):** 0.5 kg
* **Sarkaç Kütlesi ($m$):** 0.2 kg
* **Sarkaç Uzunluğu ($l$):** 0.3 m
* Sistem dikey denge noktası ($\phi = 0$) etrafında doğrusallaştırılarak 4. dereceden durum-uzayı matrisleri ($A, B, C, D$) oluşturulmuştur.

## Kontrol Yöntemleri ve Bulgular
* **LQR Kontrolcü:** Durum ağırlık matrisi $Q = \text{diag}(10, 1, 100, 1)$ ve kontrol eforu ağırlığı $R = 0.1$ seçilerek hem sarkaç açısı hem de araba pozisyonu aynı anda stabilize edilmiştir.
* **PID Kontrolcü:** Yalnızca sarkaç açısı geri beslemesi ile sönümleme sağlanmış, ancak araba pozisyonu kontrolsüz sürüklenmiştir.
* **Sonuç:** LQR kontrolcü, yaklaşık **1.5 saniye** içinde hem sarkacı dik konuma getirmiş hem de arabayı başlangıç noktasında sabit tutmuştur.

## Simülasyon Sonuçları
![Simülasyon Grafiği](results.png)

## Nasıl Çalıştırılır?
1. Repodaki `inverted_pendulum_lqr_vs_pid.m` dosyasını indirin.
2. MATLAB ortamında dosyayı açıp **Run** butonuna basın.
