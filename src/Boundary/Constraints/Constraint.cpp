//std
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Supports/Support.hpp"
#include "FEA/inc/Boundary/Constraints/Constraint.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/Solver.hpp"
#include "FEA/inc/Analysis/Assembler/Assembler.hpp"

//stabilization: dynamics enforces d2f / dt2 + 2 * alpha * df / dt + beta^2 * f = 0, which removes the drift of the constraints
//negative values (default) are automatic: alpha = beta = 3 / dt

//motion: rates of constraints with rotations in space, whose velocities are not the derivatives of the state
//m_motion(b, c, k, v, a): df / dt = b * v, d2f / dt2 = b * a + c * v / 2, k = d(b * a + c * v / 2) / dx

namespace fea
{
	namespace boundary
	{
		//constructor
		Constraint::Constraint(void) : m_dof_index{0}
		{
			return;
		}

		//destructor
		Constraint::~Constraint(void)
		{
			return;
		}

		//serialization
		void Constraint::save(FILE* file) const
		{
			//header
			fprintf(file, "Index: %d Size: %zd ", m_index, m_dof.size());
			//nodes
			fprintf(file, "Nodes: ");
			for(uint32_t node : m_nodes) fprintf(file, "%d ", node);
			//dof
			fprintf(file, "DOF: ");
			for(mesh::nodes::DOF dof : m_dof) fprintf(file, "%d ", uint32_t(dof));

		}

		//data
		double Constraint::beta(void)
		{
			return m_beta;
		}
		double Constraint::beta(double beta)
		{
			return m_beta = beta;
		}

		double Constraint::alpha(void)
		{
			return m_alpha;
		}
		double Constraint::alpha(double alpha)
		{
			return m_alpha = alpha;
		}

		Constraint::Motion Constraint::motion(void) const
		{
			return m_motion;
		}
		Constraint::Motion Constraint::motion(Motion motion)
		{
			return m_motion = motion;
		}

		Constraint::Gradient Constraint::third(void) const
		{
			return m_third;
		}
		Constraint::Gradient Constraint::third(Gradient third)
		{
			return m_third = third;
		}

		Constraint::Gradient Constraint::hessian(void) const
		{
			return m_hessian;
		}
		Constraint::Gradient Constraint::hessian(Gradient hessian)
		{
			return m_hessian = hessian;
		}

		Constraint::Gradient Constraint::gradient(void) const
		{
			return m_gradient;
		}
		Constraint::Gradient Constraint::gradient(Gradient gradient)
		{
			return m_gradient = gradient;
		}

		Constraint::Function Constraint::function(void) const
		{
			return m_function;
		}
		Constraint::Function Constraint::function(Function function)
		{
			return m_function = function;
		}

		const std::vector<uint32_t>& Constraint::nodes(void) const
		{
			return m_nodes;
		}
		const std::vector<mesh::nodes::DOF>& Constraint::dof(void) const
		{
			return m_dof;
		}

		//index
		uint32_t Constraint::index(void) const
		{
			return m_index;
		}

		//analysis
		void Constraint::check(void)
		{
			for(uint32_t node : m_nodes)
			{
				if(node >= m_boundary->model()->mesh()->nodes().size())
				{
					throw std::runtime_error("Error: Constraint " + std::to_string(m_index) + " has an out of range node!");
				}
			}
			if(m_nodes.size() != m_dof.size())
			{
				throw std::runtime_error("Error: Constraint " + std::to_string(m_index) + " nodes and dofs lists are incompatible!");
			}
			if(!m_function || !m_gradient || !m_hessian)
			{
				throw std::runtime_error("Error: Constraint " + std::to_string(m_index) + " functions are unset!");
			}
			if(m_boundary->model()->analysis()->solver()->states_set() & 1 << uint32_t(math::solvers::Solver::State::a) && !m_third && !m_motion)
			{
				throw std::runtime_error("Error: Constraint " + std::to_string(m_index) + " functions are unset!");
			}
		}
		void Constraint::setup(void)
		{
			m_dof_indexes.clear();
			for(uint32_t i = 0; i < m_nodes.size(); i++)
			{
				m_dof_indexes.push_back(m_boundary->model()->mesh()->node(m_nodes[i])->dof_index(m_dof[i]));
			}
		}
		void Constraint::dof_setup(uint32_t& dof_counter)
		{
			m_dof_index = dof_counter++;
		}
		void Constraint::state(double* xc) const
		{
			//data
			const double t = m_boundary->model()->analysis()->solver()->time_new();
			const double* x = m_boundary->model()->analysis()->solver()->state_new();
			const uint32_t nu = m_boundary->model()->analysis()->assembler()->dof_unknow();
			//state
			for(uint32_t i = 0; i < m_dof_indexes.size(); i++)
			{
				xc[i] = m_dof_indexes[i] < nu ? x[m_dof_indexes[i]] : m_boundary->support(m_dof_indexes[i] - nu)->state(t);
			}
		}
		void Constraint::velocity(double* vc) const
		{
			//data
			const double t = m_boundary->model()->analysis()->solver()->time_new();
			const double* v = m_boundary->model()->analysis()->solver()->velocity_new();
			const uint32_t nu = m_boundary->model()->analysis()->assembler()->dof_unknow();
			//velocity
			for(uint32_t i = 0; i < m_dof_indexes.size(); i++)
			{
				vc[i] = m_dof_indexes[i] < nu ? v[m_dof_indexes[i]] : m_boundary->support(m_dof_indexes[i] - nu)->velocity(t);
			}
			//rotations in space
			for(uint32_t i = 0; m_motion && i < m_dof_indexes.size(); i++)
			{
				const uint32_t ir = uint32_t(m_dof[i]) - uint32_t(mesh::nodes::DOF::Rotation_1);
				if(ir < 3) vc[i] = m_boundary->model()->mesh()->node(m_nodes[i])->angular_velocity()[ir];
			}
		}
		void Constraint::acceleration(double* ac) const
		{
			//data
			const double t = m_boundary->model()->analysis()->solver()->time_new();
			const uint32_t nu = m_boundary->model()->analysis()->assembler()->dof_unknow();
			const double* a = m_boundary->model()->analysis()->solver()->acceleration_new();
			//acceleration
			for(uint32_t i = 0; i < m_dof_indexes.size(); i++)
			{
				ac[i] = m_dof_indexes[i] < nu ? a[m_dof_indexes[i]] : m_boundary->support(m_dof_indexes[i] - nu)->acceleration(t);
			}
			//rotations in space
			for(uint32_t i = 0; m_motion && i < m_dof_indexes.size(); i++)
			{
				const uint32_t ir = uint32_t(m_dof[i]) - uint32_t(mesh::nodes::DOF::Rotation_1);
				if(ir < 3) ac[i] = m_boundary->model()->mesh()->node(m_nodes[i])->angular_acceleration()[ir];
			}
		}

		//static
		double Constraint::m_beta = -1;
		double Constraint::m_alpha = -1;
		Boundary* Constraint::m_boundary = nullptr;
	}
}