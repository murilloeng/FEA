//std
#include <map>
#include <cstring>

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Joints/Joint.hpp"
#include "FEA/inc/Mesh/Elements/Force.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Initials/Initial.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/Solver.hpp"
#include "FEA/inc/Analysis/Assembler/Assembler.hpp"

namespace fea
{
	namespace analysis
	{
		//constructor
		Solver::Solver(void) : m_eigenvalues{nullptr}, m_eigenvectors{nullptr}, m_load_combination{UINT32_MAX}
		{
			return;
		}

		//destructor
		Solver::~Solver(void)
		{
			delete[] m_eigenvalues;
			delete[] m_eigenvectors;
		}

		//data
		void Solver::enable(void)
		{
			m_analysis->m_solver = this;
		}
		void Solver::disable(void)
		{
			m_analysis->m_solver = nullptr;
		}

		WatchDOF& Solver::watch_dof(void)
		{
			return m_watch_dof;
		}

		uint32_t Solver::load_combination(void) const
		{
			return m_load_combination;
		}
		uint32_t Solver::load_combination(uint32_t load_combination)
		{
			return m_load_combination = load_combination;
		}

		math::eigen::SparseSymStd& Solver::eigen_std(void)
		{
			return m_eigen_std;
		}
		math::eigen::SparseSymGen& Solver::eigen_gen(void)
		{
			return m_eigen_gen;
		}

		//draw
		uint32_t Solver::draw_steps(void) const
		{
			return 1;
		}
		void Solver::draw_positions(float* positions_data, float scale) const
		{
			for(const mesh::nodes::Node* node : m_analysis->model()->mesh()->nodes())
			{
				//data
				const double* z = node->position();
				const uint32_t index = node->index();
				//position
				for(uint32_t i = 0; i < 3; i++)
				{
					positions_data[3 * index + i] = float(z[i]);
				}
			}
		}
		void Solver::draw_rotations(float* rotations_data, float scale) const
		{
			memset(rotations_data, 0, 3 * m_analysis->model()->mesh()->nodes().size() * sizeof(float));
		}
		void Solver::draw_forces(float* forces_data, mesh::elements::Force force) const
		{
			//data
			const uint32_t ns = draw_steps();
			const uint32_t nf = uint32_t(mesh::elements::Force::Last);
			const uint32_t ne = m_analysis->model()->mesh()->elements().size();
			//forces
			for(uint32_t i = 0; i < ns * ne; i++)
			{
				const uint32_t index = nf * i + uint32_t(force);
				forces_data[i] = index < m_forces_data.size() ? float(m_forces_data[index]) : 0;
			}
		}
		void Solver::draw_state(float* state_data, mesh::nodes::DOF dof) const
		{
			memset(state_data, 0, m_analysis->model()->mesh()->nodes().size() * sizeof(float));
		}

		//analysis
		void Solver::check(void)
		{
			m_watch_dof.check();
		}
		void Solver::setup(void)
		{
			cleanup();
			allocate();
			math::solvers::Solver::setup();
			math::solvers::Solver::m_watch_dof = m_analysis->model()->mesh()->node(m_watch_dof.m_node)->dof_index(m_watch_dof.m_dof);
		}
		void Solver::allocate(void)
		{
			//data
			const uint32_t nm = m_eigen_std.modes();
			const uint32_t nu = m_analysis->m_assembler->dof_unknow();
			//eigen
			delete[] m_eigenvalues;
			delete[] m_eigenvectors;
			m_eigenvalues = new double[nu];
			m_eigenvectors = new double[nu * nm];
			//allocate
			m_forces_data.clear();
			math::solvers::Solver::allocate(nu);
			memset(m_x_old, 0, m_size * sizeof(double));
			if(m_v_old) memset(m_v_old, 0, m_size * sizeof(double));
			if(m_a_old) memset(m_a_old, 0, m_size * sizeof(double));
			//initials
			apply_initials();
		}
		void Solver::apply_initials(void)
		{
			//dynamic solvers only
			if(!m_v_old) return;
			const uint32_t nu = m_analysis->m_assembler->dof_unknow();
			std::map<mesh::nodes::Node*, math::Vec3> rotations;
			for(const boundary::Initial* initial : m_analysis->model()->boundary()->initials())
			{
				mesh::nodes::Node* node = initial->node();
				const uint32_t dof_index = node->dof_index(initial->dof());
				const uint32_t ir = uint32_t(initial->dof()) - uint32_t(mesh::nodes::DOF::Rotation_1);
				if(dof_index >= nu) continue;
				m_v_old[dof_index] = initial->velocity();
				if(!node->m_rotation || ir > 2) m_x_old[dof_index] = initial->state();
				else rotations.try_emplace(node, 0., 0., 0.).first->second[ir] = initial->state();
			}
			//rotations in space: the state is the increment from the node rotation
			for(const std::pair<mesh::nodes::Node* const, math::Vec3>& rotation : rotations)
			{
				for(mesh::nodes::Node* node : m_analysis->model()->mesh()->nodes())
				{
					if(!node->m_rotation || node->dof_index(mesh::nodes::DOF::Rotation_1) != rotation.first->dof_index(mesh::nodes::DOF::Rotation_1)) continue;
					*node->m_rotation = math::ASO3(rotation.second).exp();
				}
			}
			for(mesh::joints::Joint* joint : m_analysis->model()->mesh()->joints()) joint->start();
		}
		bool Solver::linear(void) const
		{
			return false;
		}
		void Solver::record_forces(uint32_t step)
		{
			//data
			const uint32_t nf = uint32_t(mesh::elements::Force::Last);
			const uint32_t ne = m_analysis->model()->mesh()->elements().size();
			//record
			m_forces_data.resize(nf * ne * (step + 1), 0);
			m_analysis->assembler()->assemble_forces(m_forces_data.data() + nf * ne * step, linear());
		}

		//static
		Analysis* Solver::m_analysis = nullptr;
	}
}