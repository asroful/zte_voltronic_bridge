# zte_voltronic_bridge
Rangkaian penghubung inverter Xindun(prime) dengan protocol voltronic dengan baterai ZTE R321

# Ringkasan Koneksi Sesuai Sketsa Arduino
## Wemos D1 ke Modul RS485 #1 (Inverter Voltronic, 9600 8N1):
	*1	TX (D8) ke RXD modul, RX (D7) ke TXD modul, Menggunakan fitur Swap ke secondary UART PIN hardware serial. 
	*2	Lepaskan jalur TX/RX saat upload program dari Arduino IDE agar tidak bentrok dengan USB-to-Serial.
## Wemos D1 ke Modul RS485 #2 (Bus Baterai ZTE 0x01 & 0x02, 9600 8E1):
	*1	D5 (GPIO14) sebagai RX ke TXD modul, D6 (GPIO12) sebagai TX ke RXD modul, plus catu daya dan GND bersama.
	*2	Topologi Bus RS485:	Sambungkan paralel A+ ke A+ dan B- ke B- (serta referensi GND bila diperlukan) untuk seluruh baterai ZTE pada bus bersama, dengan resistor termination 120 Ω di ujung bus.
## Kestabilan Watchdog: Pemanggilan yield() ditempatkan di setiap pembacaan register dan antar-baterai agar ESP8266 tidak mengalami reset saat jumlah baterai bertambah hingga 10 unit.
## Tambahab resistor 10k 2 paralel menjadi 5k di pin D8 dan GND berguna untuk Pull-Down resistor supaya tidak gagal boot, karena pin D8 sudah terpasang permanen dengan IC lain.
