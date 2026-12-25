//std
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Assembler/Assembler.hpp"
#include "FEA/inc/Analysis/Solvers/StaticLinear.hpp"

namespace fea
{
	namespace analysis
	{
		//solve
		void StaticLinear::solve(void)
		{
			//data
			m_p_new = 1;
			m_analysis->assembler()->request().m_U = true;
			m_analysis->assembler()->request().m_V = true;
			m_analysis->assembler()->request().m_K = true;
			m_analysis->assembler()->request().m_f = true;
			//residue
			reset(), m_analysis->assembler()->assemble();
			for(uint32_t i = 0; i < m_size; i++) m_r[i] = m_fe[i] + m_fd[i] - m_fi[i];
			//solve
			if(!(m_status = math::solvers::Solver::solve(m_K, m_r, m_dx)))
			{
				throw std::runtime_error("Error: Static Linear solver failed to solve the linear system!");
			}
			for(uint32_t i = 0; i < m_size; i++) m_x_new[i] = m_x_old[i] + m_dx[i];
			record_forces(1);
			//print
			print();
		}

		//data
		uint32_t StaticLinear::states_set(void) const
		{
			return 1 << uint32_t(math::solvers::Solver::State::x);
		}
		uint32_t StaticLinear::forces_set(void) const
		{
			return 
				1 << uint32_t(math::solvers::Solver::Force::r)|
				1 << uint32_t(math::solvers::Solver::Force::fi)|
				1 << uint32_t(math::solvers::Solver::Force::fe)|
				1 << uint32_t(math::solvers::Solver::Force::fd);
		}
		uint32_t StaticLinear::energies_set(void) const
		{
			return 
				1 << uint32_t(math::solvers::Solver::Energy::U)|
				1 << uint32_t(math::solvers::Solver::Energy::V);
		}
		uint32_t StaticLinear::tangents_set(void) const
		{
			return 1 << uint32_t(math::solvers::Solver::Tangent::K);
		}

		//analysis
		bool StaticLinear::linear(void) const
		{
			return true;
		}

		//draw
		uint32_t StaticLinear::draw_steps(void) const
		{
			return m_status ? 2 : 1;
		}
		void StaticLinear::draw_positions(float* positions_data, float scale) const
		{
			//data
			Solver::draw_positions(positions_data, scale);
			const uint32_t nu = m_analysis->assembler()->dof_unknow();
			const uint32_t nn = m_analysis->model()->mesh()->nodes().size();
			//positions
			if(!m_status) return;
			for(const mesh::nodes::Node* node : m_analysis->model()->mesh()->nodes())
			{
				//data
				const double* z = node->position();
				const uint32_t index = node->index();
				//position
				for(uint32_t i = 0; i < 3; i++)
				{
					positions_data[3 * nn + 3 * index + i] = float(z[i]);
					if(node->dof_set() & 1 << uint32_t(fea::mesh::nodes::DOF(i)))
					{
						const uint32_t dof_index = node->dof_index(fea::mesh::nodes::DOF(i));
						positions_data[3 * nn + 3 * index + i] += 
							dof_index < nu ? scale * float(m_x_new[dof_index]) : 
							m_analysis->model()->boundary()->support(dof_index - nu)->state(m_t_new);
					}
				}
			}
		}
		void StaticLinear::draw_rotations(float* rotations_data, float scale) const
		{
			//data
			Solver::draw_rotations(rotations_data, scale);
			const uint32_t nu = m_analysis->assembler()->dof_unknow();
			const uint32_t nn = m_analysis->model()->mesh()->nodes().size();
			//positions
			if(!m_status) return;
			for(const mesh::nodes::Node* node : m_analysis->model()->mesh()->nodes())
			{
				//data
				const uint32_t index = node->index();
				//position
				for(uint32_t i = 0; i < 3; i++)
				{
					rotations_data[3 * nn + 3 * index + i] = 0;
					if(node->dof_set() & 1 << uint32_t(fea::mesh::nodes::DOF(i + 3)))
					{
						const uint32_t dof_index = node->dof_index(fea::mesh::nodes::DOF(i + 3));
						rotations_data[3 * nn + 3 * index + i] += 
							dof_index < nu ? scale * float(m_x_new[dof_index]) : 
							m_analysis->model()->boundary()->support(dof_index - nu)->state(m_t_new);
					}
				}
			}
		}
		void StaticLinear::draw_state(float* state_data, mesh::nodes::DOF dof) const
		{
			//data
			Solver::draw_state(state_data, dof);
			const uint32_t nu = m_analysis->assembler()->dof_unknow();
			const uint32_t nn = m_analysis->model()->mesh()->nodes().size();
			//state
			if(!m_status) return;
			for(const mesh::nodes::Node* node : m_analysis->model()->mesh()->nodes())
			{
				//data
				const uint32_t index = node->index();
				const bool test = node->dof_set() & 1 << uint32_t(dof);
				const uint32_t dof_index = test ? node->dof_index(dof) : 0;
				//state
				state_data[nn + index] = !test ? 0 : dof_index < nu ? 
					float(m_x_new[dof_index]) : 
					float(m_analysis->model()->boundary()->support(dof_index - nu)->state(m_t_new));
			}
		}
	}
}