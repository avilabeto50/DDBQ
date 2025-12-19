#ifndef CPFA_LOOP_FUNCTIONS_H
#define CPFA_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/plugins/robots/foot-bot/simulator/footbot_entity.h>
#include <argos3/core/simulator/entity/floor_entity.h>
#include <source/CPFA/CPFA_controller.h>
#include <argos3/plugins/simulator/entities/cylinder_entity.h>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <set>
#include <algorithm>
#include "brach_state.h"

using namespace argos;
using namespace std;

static const size_t GENOME_SIZE = 7; // There are 7 parameters to evolve





class CPFA_loop_functions : public argos::CLoopFunctions
{

	friend class CPFA_controller;
	friend class CPFA_qt_user_functions;

	

	public:
		CPFA_loop_functions();
		void Init(argos::TConfigurationNode &t_tree);
		void Reset();
		void PreStep();
		void PostStep();
		bool IsExperimentFinished();
		void PostExperiment();
		argos::CColor GetFloorColor(const argos::CVector2 &c_pos_on_floor);

		// GA Functions
		
		/* Configures the robot controller from the genome */
		void ConfigureFromGenome(Real* pf_genome);
		/* Calculates the performance of the robot in a trial */
		Real Score();
	
		/**
		 * Returns the current trial.
		 */
		UInt32 GetTrial() const;
	
		/**
		 * Sets the current trial.
		 * @param un_trial The trial number.
		 */
		void SetTrial(UInt32 un_trial);
	
		/* public helper functions */
		void UpdatePheromoneList();
		void SetFoodDistribution();

		argos::Real getSimTimeInSeconds();

		std::vector<argos::CColor>   TargetRayColorList;


		unsigned int getNumberOfRobots();
        void increaseNumDistributedFoodByOne();
		double getProbabilityOfSwitchingToSearching();
		double getProbabilityOfReturningToNest();
		double getUninformedSearchVariation();
		double getRateOfInformedSearchDecay();
		double getRateOfSiteFidelity();
		double getRateOfLayingPheromone();
		double getRateOfPheromoneDecay();
		std::vector<argos::CVector2> entryPoints = {

		};

		//ddbq variables
		size_t DepotCapacity = 1;
		size_t DepotOccupancy = 0;

 
		bool IsDepotFree() const {return DepotOccupancy < DepotCapacity; }
		void IncrementDepotOccupancy() { DepotOccupancy++; ; LOG << "Depot Occupancy: " << DepotOccupancy << std::endl; }
		void DecrementDepotOccupancy() { if (DepotOccupancy > 0) DepotOccupancy--; LOG << "Depot Occupancy: " << DepotOccupancy << std::endl; }
		bool TryAcquireDepotSlot() {
			if (DepotOccupancy < DepotCapacity) {
				return true;
			}
			return false;
		}

		struct RobotInfo{
			argos::CVector2 Position;
			int state;
		};

		std::unordered_map<std::string, RobotInfo> m_mapRobots;

		void UpdateRobotInfo(std::string id, const argos::CVector2& pos, int state){
			m_mapRobots[id] = {pos, state};
		}

		bool GetRobotInfo(std::string id, RobotInfo& info) const{
			auto it = m_mapRobots.find(id);
			if (it != m_mapRobots.end()){
				info = it->second;
				return true;
			}
			return false;
		}

		std::string FindBestAttachTarget(std::string requester_id, const argos::CVector2& requester_pos, Real max_distance) const{
			std::string best_id = "";
			argos::Real best_distance = 1e9;
			argos::Real bestScore = -1.0;

			for(const auto& kv : m_mapRobots){
				const std::string& id = kv.first;
				const RobotInfo& info = kv.second;

				if (id == requester_id) continue; // Skip self

				//only attach to heads/members
				if (info.state != static_cast<int>(BranchState::BranchHead)&& info.state != static_cast<int>(BranchState::BranchMember))
					continue;

				argos::Real distance = (requester_pos - info.Position).Length();
				if (distance > max_distance) continue;

				if (distance < best_distance){
					best_distance = distance;
					best_id = id;
				}
			}

			return best_id;
		}

		std::string FindClosestBlockerInFront(const std::string& myId, const argos::CVector2& myPos, Real myHeading, Real range, Real fov) const{

			std::string best_id = "";
			argos::Real best_distance = 1e9;

			argos::CVector2 headingVec(std::cos(myHeading), std::sin(myHeading));

			for(const auto& kv : m_mapRobots){
				const std::string& id = kv.first;
				const RobotInfo& info = kv.second;

				if (id == myId) continue; // Skip self

				if (info.state != static_cast<int>(BranchState::BranchHead) && info.state != static_cast<int>(BranchState::BranchMember))
					continue; //only consider heads/members

				argos::CVector2 rel = info.Position - myPos;
				argos::Real distance = rel.Length();

				if (distance > range) continue;

				if (rel.DotProduct(headingVec) <= 0) continue; // Not in front

				argos::Real angleToRobot = atan2(rel.GetY(), rel.GetX());
				argos::Real angleDiff =  angleToRobot - myHeading;

				while(angleDiff > ARGOS_PI) angleDiff -= 2 * ARGOS_PI;
				while(angleDiff < -ARGOS_PI) angleDiff += 2 * ARGOS_PI;

				if (fabs(angleDiff) > fov ) continue; // Not in FOV

				if (distance < best_distance){
					best_distance = distance;
					best_id = id;
				}	

			}
			return best_id;

			
		}



	protected:
		void setScore(double s);

		argos::CRandom::CRNG* RNG;
                size_t NumDistributedFood;
		size_t MaxSimTime;
		size_t ResourceDensityDelay;
		size_t RandomSeed;
		size_t SimCounter;
		size_t MaxSimCounter;
		size_t VariableFoodPlacement;
		size_t OutputData;
		size_t DrawDensityRate;
		size_t DrawIDs;
		size_t DrawTrails;
		size_t DrawTargetRays;
		size_t FoodDistribution;
		size_t FoodItemCount;
		size_t PowerlawFoodUnitCount;
		size_t NumberOfClusters;
		size_t ClusterWidthX;
		size_t ClusterWidthY;
		size_t PowerRank;
                size_t ArenaWidth;
                size_t SimTime; 
                Real curr_time_in_minutes; 
                Real last_time_in_minutes; 
  
		/* CPFA variables */
		argos::Real ProbabilityOfSwitchingToSearching;
		argos::Real ProbabilityOfReturningToNest;
		argos::CRadians UninformedSearchVariation;
		argos::Real RateOfInformedSearchDecay;
		argos::Real RateOfSiteFidelity;
		argos::Real RateOfLayingPheromone;
		argos::Real RateOfPheromoneDecay;
		
		/* physical robot & world variables */
		argos::Real FoodRadius;
		argos::Real FoodRadiusSquared;
		argos::Real NestRadius;
		argos::Real NestRadiusSquared;
		argos::Real NestElevation;
		argos::Real SearchRadiusSquared;
		argos::Real CameraRadiusSquared;
		
		/* list variables for food & pheromones */
		std::vector<argos::CVector2> FoodList;
		std::vector<argos::CColor>   FoodColoringList;
		vector<argos::CVector2> CollectedFoodList;
                map<string, argos::CVector2> FidelityList; 
		std::vector<Pheromone>   PheromoneList; 
		std::vector<argos::CRay3>    TargetRayList;
		map<string, std::vector<CVector2> >  Trajectory;
		
		argos::CRange<argos::Real>   ForageRangeX;
		argos::CRange<argos::Real>   ForageRangeY;
		map<string, argos::CVector2> robotPosList; //qilu 06/2023
		//vector<argos::CVector2> robotPosList; //qilu 06/2023
		map<string, vector<argos::CVector2>> robotPosList3;

		
                Real   CollisionTime;
				Real RedCircleTime;
                size_t currCollisionTime; 
                size_t lastCollisionTime; 
                size_t lastNumCollectedFood;
                size_t currNumCollectedFood;
                size_t Num_robots;
      
                vector<size_t>		ForageList;
		argos::CVector2 NestPosition;
		std::vector<argos::CVector2> NestPositions;
	private:			


		/* private helper functions */
		void RandomFoodDistribution();
		void ClusterFoodDistribution();
		void PowerLawFoodDistribution();


        bool IsOutOfBounds(argos::CVector2 p, size_t length, size_t width);
		bool IsCollidingWithNest(argos::CVector2 p);
		bool IsCollidingWithFood(argos::CVector2 p);
		double score;
		int PrintFinalScore;

		
};

#endif /* CPFA_LOOP_FUNCTIONS_H */
