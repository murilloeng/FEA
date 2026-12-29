//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Rigid3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			//constructors
			Rigid3D::Rigid3D(void)
			{
				return;
			}

			//destructor
			Rigid3D::~Rigid3D(void)
			{
				return;
			}

			//analysis
			void Rigid3D::create_constraints(void) const
			{
				create_link();
			}
			void Rigid3D::create_dependencies(void) const
			{
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Rotation_1, m_nodes[1], nodes::DOF::Rotation_1);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Rotation_2, m_nodes[1], nodes::DOF::Rotation_2);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Rotation_3, m_nodes[1], nodes::DOF::Rotation_3);
			}

			//draw
			void Rigid3D::draw_setup(draw::Data& data) const
			{
				draw_link_setup(data);
			}
			void Rigid3D::draw_update(draw::Data& data) const
			{
				draw_link_update(data);
			}
		}
	}
}