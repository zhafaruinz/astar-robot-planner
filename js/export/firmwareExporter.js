/**
 * Generate ESP32 (Arduino core 3.x) firmware template.
 * Preserved from baseline astar_planner.html until Arduino Nano (ATmega328P)
 * pinout and hardware specs are verified in HARDWARE_REQUIREMENTS.md.
 */
export function generateEsp32Firmware({ planResult, wall, N, cell, params, startHeading }) {
  if (!planResult) {
    return {
      ok: false,
      error: 'Belum ada jalur yang valid untuk diekspor.'
    };
  }

  if (planResult.wp.length <= 1) {
    return {
      ok: false,
      error: 'Start dan Goal berada di sel yang sama (0 waypoint). Geser Goal terlebih dahulu sebelum mengekspor firmware.'
    };
  }

  const rows = [];
  for (let j = N - 1; j >= 0; j--) {
    let s = '';
    for (let i = 0; i < N; i++) {
      s += wall[j * N + i];
    }
    rows.push(`"${s}"`);
  }

  const wp = planResult.wp
    .slice(1)
    .map((p) => `{${p[0].toFixed(1)},${p[1].toFixed(1)}}`)
    .join(',');

  const code = `// ============================================================================
// PERINGATAN KOMPATIBILITAS HARDWARE (PHASE 1):
// Template ini menargetkan ESP32 (Arduino core 3.x) dari baseline awal.
// BELUM KOMPATIBEL dengan Robot Kelas A (Arduino Nano / ATmega328P, SRAM 2 KB).
// Jangan di-flash sebelum pinout, driver motor, dan peta PROGMEM diverifikasi
// pada HARDWARE_REQUIREMENTS.md (Phase 3).
// ============================================================================
// A* Planner -> ESP32 (Arduino core 3.x). Cek ulang PIN dan parameter sebelum upload.
#include <Wire.h>
#define CELL_CM ${cell}
#define MW ${N}
#define MH ${N}
// Peta dinding mentah: baris pertama = Y terbesar (atas), 1 = dinding
const char* MAP_ROWS[MH]={${rows.join(',')}};
const int NWP=${planResult.wp.length - 1};
const float WP[NWP][2]={${wp}}; // titik tujuan (cm), (0,0)=kiri bawah
const float START_X=${planResult.wp[0][0]},START_Y=${planResult.wp[0][1]},START_YAW=${startHeading * 90}; // 0=timur, 90=utara
// Parameter robot (ukur ulang). L=${params.LL} cm dipakai di laporan kinematika
const float WHEEL_R=${params.rr},CM_PER_TICK=2*PI*WHEEL_R/${params.ppr},SENSOR_OFFSET=5,STOP_CM=8;
const int MIN_PWM=90,MAX_PWM=200,TURN_PWM=160,MIN_TURN=90;
const float KP_H=3,KP_T=2.5,RAMP=15;
// Pin. ECHO wajib lewat pembagi tegangan 5V->3.3V. Servo: 90=depan, 180=kiri
const int ML_PWM=25,ML_A=26,ML_B=27,MR_PWM=33,MR_A=32,MR_B=13,ENC_L=34,ENC_R=35,TRIG=4,ECHO=18,SERVO=19;
volatile long cntL=0,cntR=0;
void IRAM_ATTR isrL(){cntL++;}
void IRAM_ATTR isrR(){cntR++;}
float yaw=START_YAW,gbias=0,px=START_X,py=START_Y;unsigned long tp;
float wrap(float a){while(a>180)a-=360;while(a<-180)a+=360;return a;}
float gz(){Wire.beginTransmission(0x68);Wire.write(0x47);Wire.endTransmission(false);Wire.requestFrom(0x68,2);int16_t r=(Wire.read()<<8)|Wire.read();return r/131.0;}
void updateYaw(){unsigned long n=micros();yaw+=(gz()-gbias)*(n-tp)*1e-6;tp=n;}
void motor(int pwm,int a,int b,int v){v=constrain(v,-255,255);digitalWrite(a,v>0);digitalWrite(b,v<0);ledcWrite(pwm,abs(v));}
void drive(int l,int r){motor(ML_PWM,ML_A,ML_B,l);motor(MR_PWM,MR_A,MR_B,r);}
float us(){digitalWrite(TRIG,LOW);delayMicroseconds(2);digitalWrite(TRIG,HIGH);delayMicroseconds(10);digitalWrite(TRIG,LOW);long d=pulseIn(ECHO,HIGH,12000);return d?d*0.0343/2:999;}
void servoDeg(int d){ledcWrite(SERVO,(500+d*2000/180)*16383L/20000);}
float expectedDist(float x,float y,float deg){float a=deg*DEG_TO_RAD;for(float d=0;d<200;d+=1){int i=floor((x+d*cos(a))/CELL_CM),j=floor((y+d*sin(a))/CELL_CM);if(i<0||j<0||i>=MW||j>=MH||MAP_ROWS[MH-1-j][i]=='1')return d;}return 200;}
void turnTo(float tg){unsigned long t0=millis();while(millis()-t0<4000){updateYaw();float e=wrap(tg-yaw);if(fabs(e)<1.5)break;int p=constrain(KP_T*e,-TURN_PWM,TURN_PWM);if(abs(p)<MIN_TURN)p=p>0?MIN_TURN:-MIN_TURN;drive(-p,p);}drive(0,0);delay(150);}
void goTo(float tx,float ty){float dx=tx-px,dy=ty-py,dist=hypot(dx,dy),tg=atan2(dy,dx)*RAD_TO_DEG,tr=0;turnTo(tg);
 long sl=cntL,sr=cntR;unsigned long lg=0;
 while(tr<dist){updateYaw();float f=us();if(f<STOP_CM){drive(0,0);Serial.println("OBSTACLE");while(1);}
  tr=((cntL-sl)+(cntR-sr))*0.5*CM_PER_TICK;float rem=dist-tr,pf=min(1.0f,min(0.25f+tr/RAMP,0.25f+rem/RAMP));
  int b=MIN_PWM+(MAX_PWM-MIN_PWM)*pf,c=KP_H*wrap(tg-yaw);drive(b-c,b+c);
  if(millis()-lg>100){lg=millis();Serial.printf("LOG,%lu,%.1f,%.1f,%.1f,%.0f\\n",lg,px+tr*cos(tg*DEG_TO_RAD),py+tr*sin(tg*DEG_TO_RAD),yaw,f);}}
 drive(0,0);px=tx;py=ty;delay(200);}
void validate(){for(int a=-90;a<=90;a+=90){servoDeg(90+a);delay(350);Serial.printf("VAL,%d,%.0f,%.0f\\n",a,expectedDist(px,py,yaw+a)-SENSOR_OFFSET,us());}servoDeg(90);delay(300);}
void setup(){Serial.begin(115200);int o[]={ML_A,ML_B,MR_A,MR_B,TRIG};for(int p:o)pinMode(p,OUTPUT);pinMode(ECHO,INPUT);pinMode(ENC_L,INPUT);pinMode(ENC_R,INPUT);
 ledcAttach(ML_PWM,20000,8);ledcAttach(MR_PWM,20000,8);ledcAttach(SERVO,50,14);servoDeg(90);
 Wire.begin();Wire.beginTransmission(0x68);Wire.write(0x6B);Wire.write(0);Wire.endTransmission();
 delay(3000);float s=0;for(int i=0;i<500;i++){s+=gz();delay(2);}gbias=s/500; // robot harus diam saat kalibrasi
 tp=micros();attachInterrupt(ENC_L,isrL,RISING);attachInterrupt(ENC_R,isrR,RISING);
 for(int i=0;i<NWP;i++){goTo(WP[i][0],WP[i][1]);validate();}
 drive(0,0);Serial.println("GOAL");}
void loop(){}
`;

  return {
    ok: true,
    filename: 'robot_astar.ino',
    code
  };
}
