//std
#include <stdexcept>

//Math
#include "Math/inc/Groups/ASO3.hpp"
#include "Math/inc/Groups/GSO3.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Joints/Rigid3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Assembler/Data.hpp"
#include "FEA/inc/Analysis/Assembler/Request.hpp"

//rigid body: the joint can have a mass, which moves with the first node and only acts in dynamics. The center of mass is
//relative to the first node and the inertia is relative to the center of mass, both in the initial configuration.

//with q = R' * a the material acceleration of the node, w and s its angular velocity and acceleration, and J its inertia:
//f = m * R * (q + s x c + w x (w x c)), t = m * c x q + J * s + w x (J * w)

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			//constructors
			Rigid3D::Rigid3D(void) : m_mass{0}, m_center{0, 0, 0}, m_inertia(math::Mode::zeros)
			{
				return;
			}

			//destructor
			Rigid3D::~Rigid3D(void)
			{
				return;
			}

			//data
			double Rigid3D::mass(void) const
			{
				return m_mass;
			}
			double Rigid3D::mass(double mass)
			{
				return m_mass = mass;
			}

			math::Vec3 Rigid3D::center(void) const
			{
				return m_center;
			}
			math::Vec3 Rigid3D::center(const math::Vec3& center)
			{
				return m_center = center;
			}

			math::Mat3 Rigid3D::inertia(void) const
			{
				return m_inertia;
			}
			math::Mat3 Rigid3D::inertia(const math::Mat3& inertia)
			{
				return m_inertia = inertia;
			}

			//analysis
			void Rigid3D::check(void)
			{
				Joint::check();
				if(m_mass < 0)
				{
					throw std::runtime_error("Error: Rigid3D joint mass is negative!");
				}
				if((m_inertia - m_inertia.transpose()).norm() > 1.00e-05 * m_inertia.norm())
				{
					throw std::runtime_error("Error: Rigid3D joint inertia is not symmetric!");
				}
			}
			void Rigid3D::setup(void)
			{
				//data
				m_dof_indexes.clear();
				const nodes::Node* node = m_mesh->node(m_nodes[0]);
				const nodes::DOF dofs[] = {
					nodes::DOF::Translation_1, nodes::DOF::Translation_2, nodes::DOF::Translation_3,
					nodes::DOF::Rotation_1, nodes::DOF::Rotation_2, nodes::DOF::Rotation_3
				};
				//dof
				if(m_mass == 0 && m_inertia.norm() == 0) return;
				for(nodes::DOF dof : dofs) m_dof_indexes.push_back(node->dof_index(dof));
			}
			void Rigid3D::compute(analysis::Data& data)
			{
				//check
				if(!data.m_request->m_time) return;
				//data
				const double m = m_mass;
				const math::Vec3 c = m_center;
				const nodes::Node* node = m_mesh->node(m_nodes[0]);
				const nodes::DOF dofs[] = {nodes::DOF::Translation_1, nodes::DOF::Translation_2, nodes::DOF::Translation_3};
				const math::Vec3 v(node->velocity(dofs[0]), node->velocity(dofs[1]), node->velocity(dofs[2]));
				const math::Vec3 a(node->acceleration(dofs[0]), node->acceleration(dofs[1]), node->acceleration(dofs[2]));
				//kinematics
				const math::ASO3 r = node->rotation_aso3();
				const math::Mat3 T = r.jacobian();
				const math::Mat3 R = node->rotation_gso3().matrix();
				const math::Vec3 w = node->angular_velocity();
				const math::Vec3 s = node->angular_acceleration();
				const math::Vec3 q = R.transpose() * a;
				const math::Vec3 p = s.cross(c) + w.cross(w.cross(c));
				//force
				const math::Mat3 J = m_inertia - m * c.spin() * c.spin();
				const math::Vec3 t = m * c.cross(q) + J * s + w.cross(J * w);
				//energy
				if(data.m_request->m_T) data.m_T = m * v.inner(v) / 2 + m * v.inner(R * w.cross(c)) + w.inner(J * w) / 2;
				//force
				if(data.m_request->m_f)
				{
					math::Vector<6> f;
					f.span<3, 1>(0, 0) = m * (a + R * p);
					f.span<3, 1>(3, 0) = T.transpose() * t;
					f.write(data.m_f);
				}
				//tangents
				if(data.m_request->m_M)
				{
					math::Matrix<6, 6> M;
					M.span<3, 3>(0, 0) = m * math::Mat3().eye();
					M.span<3, 3>(0, 3) = -m * R * c.spin();
					M.span<3, 3>(3, 0) = +m * T.transpose() * c.spin() * R.transpose();
					M.span<3, 3>(3, 3) = T.transpose() * J;
					M.write(data.m_M);
				}
				if(data.m_request->m_C)
				{
					math::Matrix<6, 6> C(math::Mode::zeros);
					C.span<3, 3>(0, 3) = -m * R * (w.cross(c).spin() + w.spin() * c.spin());
					C.span<3, 3>(3, 3) = T.transpose() * (w.spin() * J - math::Vec3(J * w).spin());
					C.write(data.m_C);
				}
				if(data.m_request->m_K)
				{
					math::Matrix<6, 6> K(math::Mode::zeros);
					K.span<3, 3>(0, 3) = -m * R * p.spin() * T;
					K.span<3, 3>(3, 3) = r.jacobian_gradient(t) + m * T.transpose() * c.spin() * q.spin() * T;
					K.write(data.m_K);
				}
			}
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