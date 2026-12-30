#include "controller_core.h"
#include <cstdio>
#include <cmath>
int main(int argc,char**argv){FILE*f=fopen(argc>1?argv[1]:"rec.txt","r");int n;if(fscanf(f,"%d",&n)!=1)return 1;
 tip::Controller c; bool started=false; double maxd=0; int modeMismatch=0,firstMis=-1,last=-1;
 for(int i=0;i<n;i++){double th[3],x,v,cmd,mode,ev;if(fscanf(f,"%lf %lf %lf %lf %lf %lf %lf %lf",&th[0],&th[1],&th[2],&x,&v,&cmd,&mode,&ev)!=8)return 2;
  if(!started){c.start_swing((float)x);started=true;}
  if(ev>0.5){if(!c.start_sequence(true))printf("start_sequence refused at %d (mode %d)\n",i,c.mode);}
  float t3[3]={(float)th[0],(float)th[1],(float)th[2]};c.estimate(t3,(float)x,(float)v);float u=c.command();
  double d=fabs(u-cmd);if(d>maxd)maxd=d;if((int)mode!=c.mode){modeMismatch++;if(firstMis<0)firstMis=i;}
  if(c.mode!=last){printf("step %5d t=%6.3f C++ mode %d (JS %d) pose %s\n",i,i*0.004,c.mode,(int)mode,c.pose_name());last=c.mode;}}
 printf("max |cmd C++ - JS| = %.3g m/s^2, mode mismatches %d (first %d)\n",maxd,modeMismatch,firstMis);}
