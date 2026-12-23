/* Isolated R02N short-edge experiment. Only enable after bench calibration. */
enum { SEEK,LOWER,BREAKOUT,PIVOT,LIFT,RETREAT,SWEEP0,SWEEP,AIM,INTO,DROP,CHECK_ONE,EXTRACT,TURN_HOME,FIND_BAY,DRIVE_BAY,RELEASE,EXIT_BAY,FINISHED,STOP_N };
static const char *oval_names[]={"SEEK","LOWER","BREAKOUT","PIVOT","LIFT","RETREAT","SWEEP0","SWEEP","AIM","INTO","DROP","CHECK_ONE","EXTRACT","TURN_HOME","FIND_BAY","DRIVE_BAY","RELEASE","EXIT_BAY","FINISHED","STOP_N"};
static int np,origin,seen_n,best_yaw,score_n,heading_n,retries_n,angle_n;
static uint32_t begun_n;
static void oval_go(int k){
 np=k;origin=chassis_get_odom_mm();begun_n=hal_millis();seen_n=0;chassis_stop();
}
static void oval_reset(void){
 retries_n=0;heading_n=0;angle_n=1800;oval_go(SEEK);
}
static int err_n(int target){
 int e=target-imu_get_yaw_tdeg();
 while(e>1800)e-=3600;
 while(e< -1800)e+=3600;
 return e;
}
static void steer_n(int speed,int target,int limit){
 chassis_set_vw(speed,clamp_i32(err_n(target)/4,-limit,limit));
}
static void oval_tick(const mission_vision_t *v,int fresh){
 int t=(int)(hal_millis()-begun_n),dist=chassis_get_odom_mm()-origin;
 int yaw=imu_get_yaw_tdeg(),fl=v->flags,dx=v->dx,dy=v->dy;
 int target=(fl&MV_TARGET)!=0,clear=target && !(fl&MV_MULTI);
 int side,score;
 if((np==FIND_BAY || np==DRIVE_BAY) && v->view!=MV_VIEW_ZONE){
  chassis_stop();
  if(t>1800)oval_go(STOP_N);
  else if(fresh)k230_send_cmd("ZONE",trip.session);
  return;
 }
 if(fl&(MV_HAZARD|MV_OPPONENT)){oval_go(STOP_N);return;}
 if(t>10500 && np!=STOP_N && np!=FINISHED){oval_go(STOP_N);return;}
 if(np==STOP_N || np==FINISHED){chassis_stop();return;}
 servo_set_claw_target((np>=LOWER && np<=PIVOT)||(np>=DROP && np<=DRIVE_BAY)?((np==DRIVE_BAY && (fl&MV_ZONE_CLEAR))?1768:1800):np==RELEASE?1668:1240);
 if(np==INTO && fresh && target)angle_n=clamp_i32(angle_n+dy/3,1760,2220);
 servo_set_gimbal_target(np==INTO?angle_n:np>=DROP && np<=EXTRACT?2220:np==DRIVE_BAY?1790:np>=TURN_HOME?1640:1800);
 switch(np){
 case SEEK:
  if(fresh){if(fl&MV_CLUSTER)seen_n++;else seen_n=0;}
  if(seen_n>=2)oval_go(LOWER);
  else if(t>1400)oval_go(STOP_N);
  break;
 case LOWER:
  if(t>900 && servo_get_claw_us()==1800)oval_go(BREAKOUT);
  break;
 case BREAKOUT:
  steer_n(108,0,18);
  if(dist>=660)oval_go(PIVOT);
  else if(t>3500)oval_go(STOP_N);
  break;
 case PIVOT:
  steer_n(0,650,46);
  if(magnitude(err_n(650))<45)oval_go(LIFT);
  break;
 case LIFT:
  if(t>=780 && servo_get_claw_us()==1240)oval_go(RETREAT);
  break;
 case RETREAT:
  steer_n(-70,650,18);
  if(dist<=-650)oval_go(SWEEP0);
  else if(t>4200)oval_go(STOP_N);
  break;
 case SWEEP0:
  if(fresh && clear && magnitude(dx)<85 && v->pixels>4500){angle_n=1800;oval_go(INTO);break;}
  steer_n(0,-210,42);
  if(magnitude(err_n(-210))<45){score_n=-10000;oval_go(SWEEP);}
  break;
 case SWEEP:
  if(fresh && clear && magnitude(dx)<65 && v->pixels>3700){angle_n=1800;oval_go(INTO);break;}
  chassis_set_vw(0,23);
  if(fresh && clear && magnitude(dx)<200){
   score=dy-magnitude(dx)/2;
   if(score>score_n){score_n=score;best_yaw=yaw-dx;}
  }
  if(yaw>1550){
   if(score_n> -10000)oval_go(AIM);
   else if(retries_n++<1)oval_go(SWEEP0);else oval_go(STOP_N);
  }
  break;
 case AIM:
  steer_n(0,best_yaw,46);
  if(magnitude(err_n(best_yaw))<40){angle_n=1800;oval_go(INTO);}
  break;
 case INTO:
  if(!target){chassis_stop();if(fresh && ++seen_n>6){if(retries_n++<1)oval_go(SWEEP0);else oval_go(STOP_N);}break;}
  seen_n=0;
  side=clamp_i32(-dx/6,-24,24);
  chassis_set_vw(magnitude(dx)>65?0:(v->pixels<9000?43:18),side);
  if(v->pixels>=31000 && magnitude(dx)<42){
    chassis_stop();
    if(clear && t>300)oval_go(DROP);else if(!clear && t>1500)oval_go(STOP_N);
  }
  if(dist>710)oval_go(STOP_N);
  break;
 case DROP:
  if(t>=900 && servo_get_claw_us()==1800)oval_go(CHECK_ONE);
  break;
 case CHECK_ONE:
  if(fresh){if(clear && v->pixels>8000 && magnitude(dx)<195)seen_n++;else seen_n=0;}
  if(seen_n>=3){heading_n=yaw;oval_go(EXTRACT);}
  else if(t>950)oval_go(STOP_N);
  break;
 case EXTRACT:
  if(fresh){if(clear && v->pixels>8000 && magnitude(dx)<195)seen_n=0;else seen_n++;}
  if(seen_n>=3){oval_go(STOP_N);break;}
  steer_n(-38,heading_n,14);
  if(dist<=-240)oval_go(TURN_HOME);
  break;
 case TURN_HOME:
  steer_n(0,1800,36);
  if(magnitude(err_n(1800))<40){oval_go(FIND_BAY);k230_send_cmd("ZONE",trip.session);}
  break;
 case FIND_BAY:
  if(fl&MV_ZONE){
   chassis_set_vw(0,clamp_i32(-v->zone_dx/8,-20,20));
   if(magnitude(v->zone_dx)<30 && fresh && ++seen_n>=2)oval_go(DRIVE_BAY);
  }else chassis_set_vw(0,-12);
  break;
 case DRIVE_BAY:
  if(!(fl&MV_ZONE)){chassis_stop();break;}
  if(fl&MV_ZONE_CLEAR){servo_set_claw_target(1768);steer_n(34,1800,23);}
  else chassis_set_vw(66,clamp_i32(-(v->zone_dx+63)/7,-23,23));
  if(fl&MV_ZONE_NEAR){heading_n=1800;oval_go(RELEASE);}
  break;
 case RELEASE:
  if(ZONE_FIRST_RPM<=0){oval_go(STOP_N);break;}
  if(t>450)steer_n(ZONE_FIRST_RPM,heading_n,10);
  if(dist>=ZONE_FIRST_PUSH_MM)oval_go(EXIT_BAY);
  break;
 case EXIT_BAY:
  steer_n(-28,heading_n,12);
  if(dist<=-160)oval_go(FINISHED);
  break;
 }
}





