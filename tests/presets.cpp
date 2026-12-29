#include "scene.h"
#include "features/movement/complexad/ComplexADTickLog.h"
int main(){
    namespace T = ComplexAD::Trials;
    SetCores(1);
    check(T::Decode(255)==T::Base && T::requested==0 && T::applied==0, "baseline on startup or bad input");
    static_assert(kOptMax >= 22 && kFirstMax>=57);
    static_assert(T::Base==0 && T::Blend==6 && T::SteadyMicro==7);
    TickLog::Buffer buffer;
    for(int m=0;m<T::Count;++m){
        Clear();auto in=In({50.f,50.f});
        const auto safe=in.settings.safeWalk;const auto keys=in.settings.keysCrossGround;
        const auto horizon=in.settings.horizonMs;
        S->smoothFirstOff=true;S->smoothBetweenOff=false;
        T::Configure(m,in,*S);
        check(in.trialId==m && in.speed==.0075f && in.settings.horizonMs==horizon && in.settings.safeWalk==safe && in.settings.keysCrossGround==keys,"settings preserved");
        check(S->smoothFirstOff==(m!=T::Smooth && m!=T::SteadyMicro) && S->smoothBetweenOff==(m==T::FreeTurn),"smoothing switches");
        check(in.firstLegSteps==(m==T::Early?3:0),"early timing");
        int first=0,late=0;
        for (bool f:{false,true}) T::Extra(m,f,kDirCount,[&](int h,float v){
            check((h%2)==0 && h>=0 && h<16 && v==(f?.25f:.5f),"extra action");
            (f?first:late)++;
        });
        check(first==((m==T::Micro||m==T::Blend||m==T::SteadyMicro)?8:0) && late==((m==T::Side||m==T::Blend)?8:0),"candidate count");
        int legs[4];SegmentSteps(horizon,legs,in.firstLegSteps);
        check(legs[0]==(m==T::Early?3:8) && legs[0]+legs[1]+legs[2]+legs[3]==80,"2s horizon preserved");
        TickLog::Entry e{};e.trialId=in.trialId;buffer.Push(e);
        for(float v:{.25f,.5f,1.f}){
            CoreOutput cmd{};cmd.move=true;cmd.dir={v,0.f};
            auto q=FrameTarget(in,cmd,in.player,false,nullptr);
            check(std::fabs(q.x-50.f-v*in.speed*in.updateMs)<1e-4f && q.y==50.f,"movement distance matches heading magnitude");
        }
        Shot({47.f,50.f},{.01f,0.f},120.f);
        CoreOutput out{};Solve(in,out);
        check(out.best.valid && out.best.hitCount==0 && out.move && Len(out.dir)<=1.001f,"crossing dodge");
        std::printf("mode=%d moves=%d eval=%d all=%d dir=(%.3f,%.3f)\n",m,int(out.move),out.evaluated,out.evaluatedAll,out.dir.x,out.dir.y);
    }
    // B with the sensor's smooth-first-on flag must give the same
    // movement choices as H without the flag. Test fresh snapshots.
    for (int side : {-1,1}) {
        CoreOutput pair[2]{};
        for (int i=0;i<2;++i) {
            Clear();auto in=In({50.f,50.f});
            S->smoothFirstOff=(i==1);
            T::Configure(i==0 ? T::Micro : T::SteadyMicro,in,*S);
            in.hasPrevDir=true;in.prevDir={0.f,float(side)*.25f};
            Shot({47.f,50.f},{.01f,0.f},120.f);
            Solve(in,pair[i]);
        }
        check(pair[0].best.valid && pair[1].best.valid &&
              pair[0].best.hitCount==0 && pair[1].best.hitCount==0 &&
              pair[0].move==pair[1].move && pair[0].dir.x==pair[1].dir.x && pair[0].dir.y==pair[1].dir.y,
              "live B with smoothing and H agree on crossing");
    }
    for(int m=0;m<T::Count;++m)check(buffer.e[m].trialId==m,"tick stamp retained");
    Clear();auto in=In({50.f,50.f});T::Configure(T::Base,in,*S);
    check(in.trialId==0 && in.firstLegSteps==0 && S->smoothFirstOff && !S->smoothBetweenOff,"reset to A");
    std::printf("TRIALS passed %d failed %d\n",passed,failed);return failed?1:0;
}
