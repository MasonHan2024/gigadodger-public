#include "follow_checks.h"
#include "ComplexADRoute.h"
int main() { if (follow_checks()!=0) return 1; passed=0;failed=0;
    World w;
    w.Aim({95.5f,100.5f},3.f);
    const Vec2 goal{103.5f,100.5f};
    auto attach=[&](){return Route::Attach(w.in,*w.snap,goal);};
    check(!Route::Attach(w.in,*w.snap,{101.5f,101.5f}),"reject diagonal shortcut");
    check(!Route::Attach(w.in,*w.snap,{115.f,100.5f}),"reject long leg");
    w.in.hasIntent=true; check(!attach(),"manual keys");w.in.hasIntent=false;
    w.snap->spin.has=true; check(!attach(),"spin");w.snap->spin.has=false;
    w.snap->air.has=true; check(!attach(),"air");w.snap->air.has=false;
    w.snap->anchor.has=true;check(!attach(),"lantern");w.snap->anchor.has=false;
    auto& f=w.grid->flags[32*kGridSide+33];
    for(auto mask:{0,int(kTileKnown|kTileBlocked),int(kTileKnown|Movement::TileOccupancy::kTileDamaging)}){
        f=mask;check(!attach(),"missing floor, wall or damaging floor");
    }
    f=kTileKnown;
    check(attach(),"known straight leg");
    check(w.in.settings.rangeMode==RangeMode::Off&&!w.in.settings.crowd,"disable competing pulls for this solve");
    auto empty=[](float){};
    const auto r=w.Loop(700.f,500.f,empty);
    std::printf("toward goal x %.3f y %.3f\n",r.end.x,r.end.y);
    check(r.end.x>102.5f,"moves despite opposite aim");
    World z;
    z.Disc({101.5f,100.5f},.62f);
    check(Route::Attach(z.in,*z.snap,goal),"route with live danger");
    const auto safe=z.Loop(600.f,500.f,empty);
    check(!safe.hitTicks,"avoid danger across path");
    // Use the actual planner and final frame target in a one-tile-wide U.
    for (int mode=0;mode<2;mode++){World maze;maze.in.settings.wallRoom=(mode==0);
    auto& g=*maze.grid;
    for(auto& f:g.flags)f=kTileKnown|kTileBlocked;
    for(int y=100;y<=104;y++)for(int x=98;x<=102;x++)
        if((y==100&&x<=100)||x==98||y==104||x==102)
            g.flags[(y-g.ty0)*kGridSide+x-g.tx0]=kTileKnown;
    g.annotated=false;AnnotateGrid(g);
    maze.Aim({105.5f,100.5f},2.f);
    Vec2 previous{};bool have=false;
    for(const Vec2 end: {Vec2{98.5f,100.5f},Vec2{98.5f,103.5f},Vec2{98.5f,104.5f},Vec2{101.5f,104.5f},Vec2{102.5f,104.5f},Vec2{102.5f,101.5f},Vec2{102.5f,100.5f}}){
        bool valid=true;
        for(int i=0;i<42&&Len(Sub(maze.in.player,end))>.28f;i++){
            maze.snap->anchor={};maze.snap->anchorFollow=false;
            if(!Route::Attach(maze.in,*maze.snap,end)){valid=false;break;}
            CoreOutput o;Solve(maze.in,o);
            const Vec2 next=Core::FrameTarget(maze.in,o,previous,have);
            if(!Core::Standable(g,next,true)){valid=false;break;}
            maze.in.player=previous=next;have=true;
            maze.in.hasPrevDir=true;maze.in.prevDir=o.dir;
        }
        std::printf("target %.1f %.1f reached %.3f %.3f\n",end.x,end.y,maze.in.player.x,maze.in.player.y);
        check(valid&&Len(Sub(maze.in.player,end))<=.28f,"frame commands around maze bend");
        if(!valid)break;
    }
    }
    printf("%d passed %d failed\n",passed,failed);
    return failed!=0;
}
