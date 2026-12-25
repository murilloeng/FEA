#pragma once

//std
#include <vector>
#include <cstdint>

//Math
#include "Math/inc/Solvers/Solver.hpp"
#include "Math/inc/Eigen/SparseSymStd.hpp"
#include "Math/inc/Eigen/SparseSymGen.hpp"

//FEA
#include "FEA/inc/Analysis/Solvers/WatchDOF.hpp"

namespace fea
{
	namespace mesh
	{
		namespace nodes
		{
			enum class DOF : uint32_t;
		}
		namespace elements
		{
			enum class Force : uint32_t;
		}
	}
	namespace analysis
	{
		class Analysis;
		class Assembler;
	}
}

namespace fea
{
	namespace analysis
	{
		class Solver : virtual public math::solvers::Solver
		{
		protected:
			//constructor
			Solver(void);

			//destructor
			~Solver(void);

		public:
			//data
			void enable(void);
			void disable(void);

			WatchDOF& watch_dof(void);

			uint32_t load_combination(uint32_t);
			uint32_t load_combination(void) const;

			math::eigen::SparseSymStd& eigen_std(void);
			math::eigen::SparseSymGen& eigen_gen(void);

			//draw
			virtual uint32_t draw_steps(void) const;
			virtual void draw_positions(float*, float) const;
			virtual void draw_rotations(float*, float) const;
			void draw_forces(float*, mesh::elements::Force) const;
			virtual void draw_state(float*, mesh::nodes::DOF) const;

		protected:
			//analysis
			void check(void) override;
			void setup(void) override;
			void allocate(void) override;
			void apply_initials(void);
			void record_forces(uint32_t);
			virtual bool linear(void) const;

			//data
			WatchDOF m_watch_dof;
			double* m_eigenvalues;
			double* m_eigenvectors;
			std::vector<double> m_forces_data;
			uint32_t m_load_combination;
			static Analysis* m_analysis;
			math::eigen::SparseSymStd m_eigen_std;
			math::eigen::SparseSymGen m_eigen_gen;

			using math::solvers::Solver::size;
			using math::solvers::Solver::rows_map;
			using math::solvers::Solver::cols_map;
			using math::solvers::Solver::watch_dof;

			//friends
			friend class fea::analysis::Analysis;
			friend class fea::analysis::Assembler;
		};
	}
}