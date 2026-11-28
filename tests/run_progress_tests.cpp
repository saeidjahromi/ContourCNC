#include <contour/service/run_progress.hpp>
#include <iostream>
#include <stdexcept>
using namespace contour;
int main() {
  unsigned checks = 0;
  auto check = [&](bool ok, const char *why) { if (!ok) throw std::runtime_error(why); ++checks; };
  try {
    auto plan = std::make_shared<planner::PlanArtifact>();
    plan->frame_count = 10'000;
    plan->feed_percent = 100;
    plan->source_spans = {{1, 0, 49}, {2, 50, 9999}};
    plan->source_mapping = {1, 2, 3};
    domain::MachineConfig config;
    const auto start = std::chrono::steady_clock::now();
    service::RunProgress p;
    p.begin(plan, 128, 1., start);
    domain::Counts3 position{};
    for (unsigned i=0;i<129;++i) {
      ++position[0];
      p.accept({{1,0,0},i<50?1u:2u,0,0.f},position,100.);
    }
    auto progress=p.progress(config);
    check(progress.at("consumed_intervals_lower_bound")==0, "Queued/in-flight frames called completed");
    check(progress.at("confirmed_complete_line")==0, "A line was completed before device consumption");
    for(unsigned i=0;i<51;++i) {++position[0]; p.accept({{1,0,0},2,0,0.f},position,100.);}
    progress=p.progress(config);
    check(progress.at("consumed_intervals_lower_bound")==51,"Buffer lower bound is not conservative");
    check(progress.at("confirmed_complete_line")==1,"Completed prior line not retained");
    check(progress.at("checkpoint_line")==2,"Checkpoint lost partial-line distinction");
    auto normal=p.timing(100.,0.,start+std::chrono::seconds(1));
    auto faster=p.timing(200.,0.,start+std::chrono::seconds(1));
    check(faster.at("remaining_seconds").get<double>() < normal.at("remaining_seconds").get<double>(),"Override does not change ETA");
    p.pause(true,start+std::chrono::seconds(2));
    check(p.timing(100.,0.,start+std::chrono::seconds(20)).at("elapsed_seconds")==2.,"Pause counts as running time");
    p.pause(false,start+std::chrono::seconds(20));
    check(p.timing(100.,0.,start+std::chrono::seconds(23)).at("elapsed_seconds")==5.,"Resume lost active elapsed time");
    p.drained();
    check(p.progress(config,true).at("consumed_intervals_lower_bound")==180,"Verified drain lost pending progress");
    check(p.progress(config,true).at("confirmed_complete_line")==1,"Partial held line marked complete");
    p.finish(false,start+std::chrono::seconds(23));
    check(p.timing(100.,0.,start+std::chrono::seconds(100)).at("elapsed_seconds")==5.,"Stopped timer kept running");
    service::RunProgress q;
    q.begin(plan,128,1.,start);
    q.accept({{1,0,0},2,0,0.f},{1,0,0},100.);
    q.drained();q.finish(true,start+std::chrono::seconds(4));
    check(q.timing(100.).at("remaining_seconds")==0.,"Complete has remaining time");
    check(q.progress(config,true).at("confirmed_complete_line")==3,"Program completion not retained");
    service::RunProgress unknown;
    unknown.begin(plan,4096,1.,start);
    for(unsigned i=0;i<200;++i)unknown.accept({{1,0,0},2,0,0.f},{i+1,0,0},100.);
    check(unknown.progress(config).at("consumed_intervals_lower_bound")==0,"Unsupported buffer capacity guessed completion");
    std::cout<<checks<<" run timing and conservative recovery checks passed\n";
    return 0;
  } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
