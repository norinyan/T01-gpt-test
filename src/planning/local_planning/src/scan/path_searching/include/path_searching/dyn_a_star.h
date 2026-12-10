// Ported from wuyi2121/SCAN-Planner main @ 348e8a590a50a5a6bbab8d8c6dcfd171f009be26. See ../NOTICE.
#ifndef _DYN_A_STAR_H_
#define _DYN_A_STAR_H_

#include <iostream>
#include <scan_compat.h>
#include <scan_compat.h>
#include <Eigen/Eigen>
#include <plan_env/grid_map.h>
#include <queue>
#include <string>

constexpr double inf = 1 >> 20;
struct ReferenceScanGridNode;
typedef ReferenceScanGridNode *ReferenceScanGridNodePtr;

enum REFERENCE_SCAN_ASTAR_RET
{
	SUCCESS,
	INIT_ERR,
	SEARCH_ERR
};

struct ReferenceScanGridNode
{
	enum enum_state
	{
		OPENSET = 1,
		CLOSEDSET = 2,
		UNDEFINED = 3
	};

	int rounds{0}; // Distinguish every call
	enum enum_state state
	{
		UNDEFINED
	};
	Eigen::Vector3i index;

	double gScore{inf}, fScore{inf};
	ReferenceScanGridNodePtr cameFrom{NULL};
};

class ReferenceScanNodeComparator
{
public:
	bool operator()(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2)
	{
		return node1->fScore > node2->fScore;
	}
};

class ReferenceScanAStar
{
private:
	ReferenceScanGrid::Ptr grid_map_;

	inline void coord2gridIndexFast(const double x, const double y, const double z, int &id_x, int &id_y, int &id_z);

	double getDiagHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2);
	double getManhHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2);
	double getEuclHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2);
	inline double getHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2);

	bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

	inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
	inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;

	//bool (*checkOccupancyPtr)( const Eigen::Vector3d &pos );

	inline int checkOccupancy(const Eigen::Vector3d &pos, const double yaw) { return grid_map_->getInflateOccupancy(pos, yaw); }

	std::vector<ReferenceScanGridNodePtr> retrievePath(ReferenceScanGridNodePtr current);

	double step_size_, inv_step_size_;
	Eigen::Vector3d center_;
	Eigen::Vector3i CENTER_IDX_, POOL_SIZE_{Eigen::Vector3i::Zero()};
	const double tie_breaker_ = 1.0 + 1.0 / 10000;

	std::vector<ReferenceScanGridNodePtr> gridPath_;
    std::vector<Eigen::Vector3d> reference_;
    std::vector<Eigen::Vector3d> motion_path_;
    std::vector<std::pair<Eigen::Vector3d,double>> motion_states_;
    std::string failure_;
    REFERENCE_SCAN_ASTAR_RET planarSearch(const Eigen::Vector3d& start,const Eigen::Vector3d& goal);
    ReferenceScanGridNodePtr nodeAt(const Eigen::Vector3i& index) {
        auto& node=GridNodeMap_[index.x()][index.y()][index.z()];
        if(!node)node=new ReferenceScanGridNode;
        return node;
    }

	ReferenceScanGridNodePtr ***GridNodeMap_{nullptr};
	std::priority_queue<ReferenceScanGridNodePtr, std::vector<ReferenceScanGridNodePtr>, ReferenceScanNodeComparator> openSet_;

	int rounds_{0};

public:
	typedef std::shared_ptr<ReferenceScanAStar> Ptr;

	ReferenceScanAStar(){};
	~ReferenceScanAStar();

	void initGridMap(ReferenceScanGrid::Ptr occ_map, const Eigen::Vector3i pool_size);
    void setReference(const std::vector<Eigen::Vector3d>& points){reference_=points;}
    const std::string& failureReason()const{return failure_;}
    const auto& motionStates()const{return motion_states_;}

	REFERENCE_SCAN_ASTAR_RET AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);

	std::vector<Eigen::Vector3d> getPath();
};

inline double ReferenceScanAStar::getHeu(ReferenceScanGridNodePtr node1, ReferenceScanGridNodePtr node2)
{
	return tie_breaker_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d ReferenceScanAStar::Index2Coord(const Eigen::Vector3i &index) const
{
	return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
};

inline bool ReferenceScanAStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const
{
	idx = (((pt-center_)*inv_step_size_).array()+.5).floor().matrix().cast<int>()+CENTER_IDX_;

	if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) || idx(2) < 0 || idx(2) >= POOL_SIZE_(2))
	{
		ROS_ERROR("Ran out of pool, index=%d %d %d", idx(0), idx(1), idx(2));
		return false;
	}

	return true;
};

#endif
