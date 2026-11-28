#include <contour/ui/keyboard_map.hpp>
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <optional>
#include <vector>
using namespace contour;
int main() {
  int checks=0;
  auto check=[&](bool ok,const char *why){++checks;if(!ok)throw std::runtime_error(why);};
  try {
    ui::KeyboardInput keys;
    auto event=[&](int key,Qt::KeyboardModifiers mods,bool press=true,bool repeat=false,bool allowed=true) {
      return keys.event(key,mods,press,repeat,allowed,allowed);
    };
    check(event(Qt::Key_Right,Qt::NoModifier).continuous==domain::Vec3{1,0,0},"X hold");
    check(event(Qt::Key_Up,Qt::NoModifier).continuous==domain::Vec3{1,1,0},"XY hold");
    check(event(Qt::Key_PageDown,Qt::NoModifier).continuous==domain::Vec3{1,1,-1},"XYZ hold");
    check(!event(Qt::Key_Right,Qt::NoModifier,true,true).changed,"Repeat altered gesture");
    check(event(Qt::Key_Right,Qt::ControlModifier,false).continuous==domain::Vec3{0,1,-1},"Release uses original key role");
    event(Qt::Key_Up,Qt::NoModifier,false);event(Qt::Key_PageDown,Qt::NoModifier,false);
    check(keys.vector()==domain::Vec3{},"All released");
    auto step=event(Qt::Key_Right,Qt::ControlModifier);
    check(step.step==std::optional<domain::Vec3>(domain::Vec3{1,0,0})&&keys.vector()==domain::Vec3{},"Ctrl press single step");
    check(!event(Qt::Key_Right,Qt::ControlModifier,true,true).step,"Repeat duplicated step");
    check(!event(Qt::Key_Right,Qt::NoModifier,true,true).changed&&keys.vector()==domain::Vec3{},"Ctrl release became jog");
    check(!event(Qt::Key_Right,Qt::NoModifier).changed&&keys.vector()==domain::Vec3{},"Duplicate press became jog");
    event(Qt::Key_Right,Qt::NoModifier,false);
    check(bool(event(Qt::Key_Right,Qt::ControlModifier).step),"Fresh press did not step");
    event(Qt::Key_Right,Qt::NoModifier,false);
    check(!event(Qt::Key_Left,Qt::NoModifier,true,false,false).consumed&&keys.vector()==domain::Vec3{},"Text/focus guard");
    check(event(Qt::Key_Escape,Qt::NoModifier,true,false,false).stop,"Escape unavailable while editing");
    event(Qt::Key_Escape,Qt::NoModifier,false);
    check(event(Qt::Key_F1,Qt::NoModifier).stop,"Reset shortcut must stop");
    event(Qt::Key_F1,Qt::NoModifier,false);
    check(!event(Qt::Key_F1,Qt::ControlModifier).stop,"Modified reset consumed editor shortcut");
    for(auto [key,value]:{std::pair{Qt::Key_1,.01}, {Qt::Key_2,.1},{Qt::Key_3,1.},{Qt::Key_4,10.}}) {
      check(event(key,Qt::NoModifier).preset==value,"Step preset");event(key,Qt::NoModifier,false);
    }
    {
      // Keyboard jog on/off and the two keyboard modes have their own changeable shortcuts.
      auto toggle=event(Qt::Key_K,Qt::NoModifier);
      check(toggle.toggle_keyboard&&toggle.consumed&&!toggle.mode&&!toggle.preset&&!toggle.step&&!toggle.stop&&
            keys.vector()==domain::Vec3{},"Keyboard jog shortcut");
      check(!event(Qt::Key_K,Qt::NoModifier,true,true).toggle_keyboard,"Key repeat toggled keyboard jog again");
      event(Qt::Key_K,Qt::NoModifier,false);
      auto step=event(Qt::Key_S,Qt::NoModifier);
      check(step.mode==std::optional<int>(1)&&!step.toggle_keyboard&&!step.preset,"Step mode shortcut");
      event(Qt::Key_S,Qt::NoModifier,false);
      auto continuous=event(Qt::Key_C,Qt::NoModifier);
      check(continuous.mode==std::optional<int>(0),"Continuous mode shortcut");event(Qt::Key_C,Qt::NoModifier,false);
      check(!event(Qt::Key_S,Qt::ControlModifier).mode,"Ctrl+S was taken as a mode shortcut");
      event(Qt::Key_S,Qt::NoModifier,false);
      check(!event(Qt::Key_K,Qt::NoModifier,true,false,false).toggle_keyboard,"Shortcut fired while typing in a field");
      event(Qt::Key_K,Qt::NoModifier,false);
    }
    event(Qt::Key_Right,Qt::NoModifier);keys.clear();
    check(keys.vector()==domain::Vec3{},"Focus loss did not clear held vector");
    check(!event(Qt::Key_Right,Qt::NoModifier).changed,"Held key reactivated after focus regained");
    keys.reconcile_released([](int){return true;});
    check(!event(Qt::Key_Right,Qt::NoModifier).changed,"Physical still-held key escaped quarantine");
    keys.reconcile_released([](int){return false;});
    check(event(Qt::Key_Right,Qt::NoModifier).changed,"Lost key-up outside window swallowed fresh gesture");
    event(Qt::Key_Right,Qt::NoModifier,false);
    check(event(Qt::Key_Right,Qt::NoModifier).changed,"Fresh key after focus loss failed");
    keys.clear();event(Qt::Key_Right,Qt::NoModifier,false);
    auto modeStep=keys.event(Qt::Key_Right,Qt::NoModifier,true,false,true,true,true);
    check(bool(modeStep.step)&&keys.vector()==domain::Vec3{},"Selected Step mode not bounded");
    check(!keys.event(Qt::Key_Right,Qt::NoModifier,true,true,true,true,true).step,"Step mode repeats");
    keys.reconcile_released([](int){return true;},true);
    check(!keys.event(Qt::Key_Right,Qt::NoModifier,true,false,true,true,false).changed,"Mode switch rearmed held step key");
    keys.reconcile_released([](int){return false;},true);
    check(event(Qt::Key_Right,Qt::NoModifier).changed,"Released tombstone not recovered");
    keys.reconcile_released([](int){return false;},true);
    check(keys.vector()==domain::Vec3{1,0,0},"Quarantine reconciliation removed live gesture");
    event(Qt::Key_Right,Qt::NoModifier,false);
    auto binding=ui::KeyboardBindings::defaults();binding.keys[0]=Qt::Key_D;
    keys.bindings(binding);check(event(Qt::Key_D,Qt::NoModifier).continuous==domain::Vec3{1,0,0},"Custom direction");
    check(ui::KeyboardBindings::from_json(binding.json()).keys==binding.keys,"Mapping persistence");
    {
      // A mapping saved before the three new shortcuts existed keeps every key the operator chose
      // and gets a free key for each new action.
      const auto base=ui::KeyboardBindings::defaults();
      std::vector<int> saved(base.keys.begin(),base.keys.begin()+12);
      saved[0]=Qt::Key_K;saved[1]=Qt::Key_S; // The operator already uses K and S for X moves.
      const auto migrated=ui::KeyboardBindings::from_json({{"schema",1},{"keys",saved}});
      check(std::equal(saved.begin(),saved.end(),migrated.keys.begin())&&migrated.validate().empty()&&
            migrated.keys[12]==Qt::Key_J&&migrated.keys[13]==Qt::Key_C&&migrated.keys[14]==Qt::Key_T,
            "Older keyboard mapping was not migrated with free keys");
      // Even when every preferred key of one new action is taken, the operator's keys survive.
      saved=std::vector<int>(base.keys.begin(),base.keys.begin()+12);
      saved[0]=Qt::Key_K;saved[1]=Qt::Key_J;saved[2]=Qt::Key_F6;
      const auto crowded=ui::KeyboardBindings::from_json({{"schema",1},{"keys",saved}});
      check(std::equal(saved.begin(),saved.end(),crowded.keys.begin())&&crowded.validate().empty()&&
            crowded.keys[12]==Qt::Key_A,"A crowded older mapping lost the operator's keys");
      bool refused=false;
      try{ui::KeyboardBindings::from_json({{"schema",1},{"keys",std::vector<int>(5,Qt::Key_A)}});}
      catch(const std::exception &){refused=true;}
      check(refused,"A mapping of an unknown size was accepted");
    }
    binding.keys[1]=Qt::Key_D;check(!binding.validate().empty(),"Conflicting key accepted");
    binding=ui::KeyboardBindings::defaults();binding.keys[0]=Qt::Key_D|Qt::CTRL;check(!binding.validate().empty(),"Modifier binding accepted");
    binding=ui::KeyboardBindings::defaults();binding.keys[6]=Qt::Key_F2;check(!binding.validate().empty(),"Escape stop remapped");
    std::cout<<"Keyboard input: "<<checks<<" checks passed; no service or hardware loaded.\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}
}
