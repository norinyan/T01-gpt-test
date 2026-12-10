// Ported from wuyi2121/SCAN-Planner main @ 348e8a590a50a5a6bbab8d8c6dcfd171f009be26. See ../NOTICE.
#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <cmath>
#include <unordered_map>

using namespace std;
using namespace Eigen;

ReferenceScanAStar::~ReferenceScanAStar() {
    if(!GridNodeMap_)return;
    for(int i=0;i<POOL_SIZE_(0);++i){
        for(int j=0;j<POOL_SIZE_(1);++j){
            for(int k=0;k<POOL_SIZE_(2);++k)delete GridNodeMap_[i][j][k];
            delete[] GridNodeMap_[i][j];
        }
        delete[] GridNodeMap_[i];
    }
    delete[] GridNodeMap_;
}

void ReferenceScanAStar::initGridMap(ReferenceScanGrid::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;
    grid_map_ = occ_map;
    if(grid_map_->planarMotion())return;

    GridNodeMap_ = new ReferenceScanGridNodePtr **[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new ReferenceScanGridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            // Terrain windows have many Z layers, but only their surface is
            // searched. Allocate visited nodes lazily, as in the company port.
            GridNodeMap_[i][j] = new ReferenceScanGridNodePtr[POOL_SIZE_(2)]{};
        }
    }

}

REFERENCE_SCAN_ASTAR_RET ReferenceScanAStar::planarSearch(const Vector3d& start,const Vector3d& goal)
{
    // Heading is part of a wheel state, not the direction of whichever edge
    // happened to close its XY cell first. Align the lattice with the throat.
    auto wrap=[](double a){return std::atan2(std::sin(a),std::cos(a));};
    vector<double> headings{grid_map_->startYaw(),grid_map_->goalYaw()};
    for(int i=0;i<16;++i)headings.push_back(grid_map_->axisYaw()+i*std::acos(-1.)/8.);
    for(auto& a:headings)a=wrap(a);
    sort(headings.begin(),headings.end());
    headings.erase(unique(headings.begin(),headings.end(),[](double a,double b){return std::abs(a-b)<1e-6;}),headings.end());
    const auto heading=[&](double yaw){int at=0;double error=INFINITY;
        for(size_t i=0;i<headings.size();++i){double d=std::abs(wrap(headings[i]-yaw));if(d<error){error=d;at=int(i);}}return at;};
    const double c=std::cos(grid_map_->axisYaw()),s=std::sin(grid_map_->axisYaw());
    auto state_key=[&](const Vector3d& p,int h)->long long{
        const Vector3d d=p-start;
        const int x=int(std::floor((c*d.x()+s*d.y())/step_size_+.5))+CENTER_IDX_.x();
        const int y=int(std::floor((-s*d.x()+c*d.y())/step_size_+.5))+CENTER_IDX_.y();
        if(x<1||y<1||x>=POOL_SIZE_.x()-1||y>=POOL_SIZE_.y()-1)return -1;
        return (static_cast<long long>(x)*POOL_SIZE_.y()+y)*headings.size()+h;
    };
    const int first=heading(grid_map_->startYaw()),last=heading(grid_map_->goalYaw());
    if(!grid_map_->motionFree(start,headings[first],start,headings[first])){
        failure_="动作起点包络受阻";return REFERENCE_SCAN_ASTAR_RET::INIT_ERR;}
    if(!grid_map_->motionFree(goal,headings[last],goal,headings[last])){
        failure_="动作终点包络受阻";return REFERENCE_SCAN_ASTAR_RET::INIT_ERR;}
    struct State {Vector3d p;int yaw,parent;double g;};
    struct Entry {double f;int index;bool operator<(const Entry& b)const{return f>b.f;}};
    vector<State> nodes{{start,first,-1,0.}};
    priority_queue<Entry> open;open.push({(goal-start).norm(),0});
    unordered_map<long long,double> best{{state_key(start,first),0.}};
    int expanded=0;
    while(!open.empty()){
        scan_bridge::checkBudget();
        const int index=open.top().index;open.pop();const State current=nodes[index];
        const auto key=state_key(current.p,current.yaw);
        if(current.g>best.at(key)+1e-9)continue;
        ++expanded;const double yaw=headings[current.yaw];
        const double remaining=(current.p-goal).norm();
        const double direct=remaining>1e-8?std::atan2(goal.y()-current.p.y(),goal.x()-current.p.x()):yaw;
        // Analytic connection avoids expanding an entire open room merely
        // to recover the reference's exact endpoint. Every rotation and
        // translation still checks the same full-body swept envelope.
        if(grid_map_->motionFree(current.p,yaw,current.p,direct) &&
            grid_map_->motionFree(current.p,direct,goal,direct) &&
            grid_map_->motionFree(goal,direct,goal,headings[last])){
            for(int at=index;at>=0;at=nodes[at].parent)motion_states_.push_back({nodes[at].p,headings[nodes[at].yaw]});
            reverse(motion_states_.begin(),motion_states_.end());
            if(std::abs(wrap(direct-yaw))>1e-8)motion_states_.push_back({current.p,direct});
            motion_states_.push_back({goal,direct});
            if(std::abs(wrap(headings[last]-direct))>1e-8)motion_states_.push_back({goal,headings[last]});
            for(const auto& state:motion_states_)if(motion_path_.empty() || (motion_path_.back()-state.first).norm()>1e-8)motion_path_.push_back(state.first);
            return REFERENCE_SCAN_ASTAR_RET::SUCCESS;
        }
        auto visit=[&](const Vector3d& p,int h,double cost){
            const auto next_key=state_key(p,h);if(next_key<0)return;
            const double g=current.g+cost;const auto old=best.find(next_key);
            if(old!=best.end()&&g>=old->second-1e-9)return;
            if(!grid_map_->motionFree(current.p,yaw,p,headings[h]))return;
            best[next_key]=g;nodes.push_back({p,h,index,g});
            // Immutable queue costs: decreasing a node's score in-place does
            // not repair a priority_queue's heap order.
            const double bearing=std::atan2(goal.y()-p.y(),goal.x()-p.x());
            const double turn=grid_map_->turnRadius()*std::abs(wrap(bearing-headings[h]));
            open.push({g+1.0001*(goal-p).norm()+turn,int(nodes.size()-1)});
        };
        visit(current.p+step_size_*Vector3d(std::cos(yaw),std::sin(yaw),0.),current.yaw,step_size_);
        for(int direction:{-1,1}){
            const int h=(current.yaw+direction+int(headings.size()))%int(headings.size());
            visit(current.p,h,grid_map_->turnRadius()*std::abs(wrap(headings[h]-yaw)));
        }
    }
    failure_="位置/朝向搜索耗尽 expanded="+std::to_string(expanded);
    return REFERENCE_SCAN_ASTAR_RET::SEARCH_ERR;
}

double ReferenceScanAStar::getDiagHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double ReferenceScanAStar::getManhHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double ReferenceScanAStar::getEuclHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<ReferenceScanGridNodePtr> ReferenceScanAStar::retrievePath(ReferenceScanGridNodePtr current)
{
    vector<ReferenceScanGridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool ReferenceScanAStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("Start point is insdide an obstacle.");
        do
        {
            start_pt -= start_to_end * step_size_;
            if (!Coord2Index(start_pt, start_idx))
                return false;

            occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
            if (occ == -1)
            {
                ROS_WARN("[Astar] Start point outside the map region.");
                return false;
            }
        } while (occ);
    }

    occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("End point is insdide an obstacle.");
        do
        {
            end_pt += start_to_end * step_size_;
            if (!Coord2Index(end_pt, end_idx))
                return false;

            occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
            if (occ == -1)
            {
                ROS_WARN("[Astar] End point outside the map region.");
                return false;
            }
        } while (occ);
    }

    return true;
}

REFERENCE_SCAN_ASTAR_RET ReferenceScanAStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    scan_bridge::Time time_1 = scan_bridge::Time::now();
    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    motion_path_.clear();motion_states_.clear();gridPath_.clear();failure_.clear();
    if(grid_map_->planarMotion())return planarSearch(start_pt,end_pt);
    center_ = start_pt+(((end_pt-start_pt)*(.5*inv_step_size_)).array().round().matrix()*step_size_);

    std::vector<double> lengths{0.};
    for(std::size_t i=1;i<reference_.size();++i)lengths.push_back(lengths.back()+(reference_[i]-reference_[i-1]).norm());
    double lo_z=INFINITY,hi_z=-INFINITY;for(const auto& p:reference_){lo_z=std::min(lo_z,p.z());hi_z=std::max(hi_z,p.z());}
    const bool terrain=reference_.size()>1&&hi_z-lo_z>1e-6;
    auto at=[&](double arc)->Vector3d{
        for(std::size_t i=1;i<reference_.size();++i)if(arc<=lengths[i]&&lengths[i]>lengths[i-1]){
            const double u=std::clamp((arc-lengths[i-1])/(lengths[i]-lengths[i-1]),0.,1.);return reference_[i-1]+u*(reference_[i]-reference_[i-1]);}
        return reference_.back();
    };
    auto progress=[&](const Vector3d& p){
        double best=INFINITY,result=0.;
        for(std::size_t i=1;i<reference_.size();++i){const Vector3d d=reference_[i]-reference_[i-1];if(d.squaredNorm()<1e-12)continue;
            double u=std::clamp((p-reference_[i-1]).dot(d)/d.squaredNorm(),0.,1.);double e=(p-reference_[i-1]-u*d).squaredNorm();
            if(e<best){best=e;result=lengths[i-1]+u*d.norm();}}
        return result;
    };
    std::vector<Vector3d> surface;
    auto zIndex=[&](const Vector2d& xy){
        double best=INFINITY,z=surface.front().z();
        for(std::size_t i=1;i<surface.size();++i){Vector2d d=(surface[i]-surface[i-1]).head<2>();
            double u=d.squaredNorm()>1e-12?std::clamp((xy-surface[i-1].head<2>()).dot(d)/d.squaredNorm(),0.,1.):0.;
            double e=(xy-surface[i-1].head<2>()-u*d).squaredNorm();if(e<best){best=e;z=surface[i-1].z()+u*(surface[i].z()-surface[i-1].z());}}
        return int((z-center_.z())*inv_step_size_+.5)+CENTER_IDX_.z();
    };

    Vector3i start_idx, end_idx;
    bool endpoints;
    if(terrain){
        double begin=progress(start_pt),end=progress(end_pt);const double direction=end>=begin?1.:-1.;
        auto adjust=[&](double& arc,double step,Vector3i& index){
            while(arc>=0&&arc<=lengths.back()){
                scan_bridge::checkBudget();if(!Coord2Index(at(arc),index))return false;
                if(!checkOccupancy(Index2Coord(index),0.)){return true;}
                arc+=step;
            }return false;
        };
        endpoints=adjust(begin,-direction*step_size_,start_idx)&&adjust(end,direction*step_size_,end_idx);
        if(endpoints){double low=std::min(begin,end),high=std::max(begin,end);surface.push_back(at(low));
            for(std::size_t i=1;i<reference_.size();++i){if(lengths[i]>low&&lengths[i]<high){surface.push_back(reference_[i]);}}
            surface.push_back(at(high));
            start_idx.z()=zIndex(Index2Coord(start_idx).head<2>());end_idx.z()=zIndex(Index2Coord(end_idx).head<2>());
            endpoints=start_idx.z()>=0&&start_idx.z()<POOL_SIZE_.z()&&end_idx.z()>=0&&end_idx.z()<POOL_SIZE_.z()&&
                !checkOccupancy(Index2Coord(start_idx),0.)&&!checkOccupancy(Index2Coord(end_idx),0.);
        }
    }else endpoints=ConvertToIndexAndAdjustStartEndPoints(start_pt,end_pt,start_idx,end_idx);
    if (!endpoints)
    {
        ROS_ERROR("Unable to handle the initial or end point, force return!");
        return REFERENCE_SCAN_ASTAR_RET::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const Eigen::Vector2d search_start_xy = search_start.head<2>();
    const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
    const double search_xy_len2 = search_xy_delta.squaredNorm();

    auto interpolateZIndexOnSearchPlane = [&](const int x_idx, const int y_idx) -> int {
        if(terrain)return zIndex(Index2Coord(Vector3i(x_idx,y_idx,start_idx.z())).head<2>());
        if (search_xy_len2 < 1e-8)
            return start_idx(2);

        Eigen::Vector3i sample_idx(x_idx, y_idx, start_idx(2));
        const Eigen::Vector2d sample_xy = Index2Coord(sample_idx).head<2>();
        double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
        ratio = std::max(0.0, std::min(1.0, ratio));

        const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
        return static_cast<int>((z - center_(2)) * inv_step_size_ + 0.5) + CENTER_IDX_(2);
    };

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    ReferenceScanGridNodePtr startPtr = nodeAt(start_idx);
    ReferenceScanGridNodePtr endPtr = nodeAt(end_idx);

    std::priority_queue<ReferenceScanGridNodePtr, std::vector<ReferenceScanGridNodePtr>, ReferenceScanNodeComparator> empty;
    openSet_.swap(empty);

    ReferenceScanGridNodePtr neighborPtr = NULL;
    ReferenceScanGridNodePtr current = NULL;

    endPtr->index = end_idx;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = ReferenceScanGridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    openSet_.push(startPtr); //put start in open set

    double tentative_gScore;

    int num_iter = 0;
    while (!openSet_.empty())
    {
        scan_bridge::checkBudget();
        num_iter++;
        current = openSet_.top();
        openSet_.pop();

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            // scan_bridge::Time time_2 = scan_bridge::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            gridPath_ = retrievePath(current);
            return REFERENCE_SCAN_ASTAR_RET::SUCCESS;
        }
        current->state = ReferenceScanGridNode::CLOSEDSET; //move current node from open set to closed set.

        const bool volumetric=grid_map_->spatial()&&!terrain;
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            for (int vertical = volumetric?-1:0; vertical <= (volumetric?1:0); vertical++)
            {
                if (dx == 0 && dy == 0 && vertical == 0)
                    continue;

                Vector3i neighborIdx;
                neighborIdx(0) = (current->index)(0) + dx;
                neighborIdx(1) = (current->index)(1) + dy;
                neighborIdx(2) = volumetric?current->index(2)+vertical:interpolateZIndexOnSearchPlane(neighborIdx(0), neighborIdx(1));

                if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                {
                    continue;
                }

                neighborPtr = nodeAt(neighborIdx);
                neighborPtr->index = neighborIdx;

                bool flag_explored = neighborPtr->rounds == rounds_;

                if (flag_explored && neighborPtr->state == ReferenceScanGridNode::CLOSEDSET)
                {
                    continue; //in closed set.
                }

                neighborPtr->rounds = rounds_;

                const double neighbor_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
                if (checkOccupancy(Index2Coord(neighborPtr->index), neighbor_yaw))
                {
                    continue;
                }

                const int dz = neighborIdx(2) - current->index(2);
                double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                tentative_gScore = current->gScore + static_cost;

                if (!flag_explored)
                {
                    //discover a new node
                    neighborPtr->state = ReferenceScanGridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(neighborPtr); //put neighbor in open set and record it.
                }
                else if (tentative_gScore < neighborPtr->gScore)
                { //in open set and need update
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                }
            }
        scan_bridge::Time time_2 = scan_bridge::Time::now();
        if (!scan_bridge::budget_check && (time_2 - time_1).toSec() > 0.2)
        {
            ROS_WARN("Failed in A star path searching !!! 0.2 seconds time limit exceeded.");
            return REFERENCE_SCAN_ASTAR_RET::SEARCH_ERR;
        }
    }

    scan_bridge::Time time_2 = scan_bridge::Time::now();

    if ((time_2 - time_1).toSec() > 0.1)
        ROS_WARN("Time consume in A star path finding is %.3fs, iter=%d", (time_2 - time_1).toSec(), num_iter);

    return REFERENCE_SCAN_ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> ReferenceScanAStar::getPath()
{
    if(!motion_path_.empty())return motion_path_;
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    return path;
}
