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
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Constraints/Constraint.hpp"

//constraints: (R0 * n) * (R1 * s) = 0, with s the axis of the joint and n each one of its two normals

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			//constructors
			Revolute3D::Revolute3D(void) : m_axis{0, 0, 1}
			{
				return;
			}

			//destructor
			Revolute3D::~Revolute3D(void)
			{
				return;
			}

			//data
			math::Vec3& Revolute3D::axis(void)
			{
				return m_axis;
			}
			const math::Vec3& Revolute3D::axis(void) const
			{
				return m_axis;
			}

			//analysis
			void Revolute3D::check(void)
			{
				Joint::check();
				if(m_axis.norm() < 1.00e-05)
				{
					throw std::runtime_error("Error: Revolute3D joint axis is null!");
				}
			}
			void Revolute3D::create_constraints(void) const
			{
				//data
				math::Vec3 n[2];
				const math::Vec3 s = m_axis.unit();
				const nodes::Node* nodes[] = {m_mesh->node(m_nodes[0]), m_mesh->node(m_nodes[1])};
				const uint32_t nc = m_mesh->model()->boundary()->constraints().size();
				const nodes::DOF dr[] = {nodes::DOF::Rotation_1, nodes::DOF::Rotation_2, nodes::DOF::Rotation_3};
				//constraints
				s.triad(n[0], n[1]);
				for(uint32_t i = 0; i < 2; i++)
				{
					//data
					const math::Vec3 r = n[i];
					const nodes::Node* n0 = nodes[0];
					const nodes::Node* n1 = nodes[1];
					//constraint
					m_mesh->model()->boundary()->create_constraint(
						{m_nodes[0], m_nodes[0], m_nodes[0], m_nodes[1], m_nodes[1], m_nodes[1]},
						{dr[0], dr[1], dr[2], dr[0], dr[1], dr[2]}
					);
					//function
					m_mesh->model()->boundary()->constraint(nc + i)->function([r, s, n0, n1](double& f, const double*){
						f = (n0->rotation_gso3().matrix() * r).inner(n1->rotation_gso3().matrix() * s);
					});
					//gradient
					m_mesh->model()->boundary()->constraint(nc + i)->gradient([r, s, n0, n1](double* g, const double*){
						//data
						math::Vector<6> gc;
						const math::Mat3 T0 = n0->rotation_aso3().jacobian();
						const math::Mat3 T1 = n1->rotation_aso3().jacobian();
						const math::Mat3 Q = n0->rotation_gso3().matrix().transpose() * n1->rotation_gso3().matrix();
						//gradient
						gc.span<3, 1>(0, 0) = T0.transpose() * r.cross(Q * s);
						gc.span<3, 1>(3, 0) = T1.transpose() * s.cross(Q.transpose() * r);
						//write
						gc.write(g);
					});
					//hessian
					m_mesh->model()->boundary()->constraint(nc + i)->hessian([r, s, n0, n1](double* H, const double*){
						//data
						math::Matrix<6, 6> Hc;
						const math::ASO3 t0 = n0->rotation_aso3();
						const math::ASO3 t1 = n1->rotation_aso3();
						const math::Mat3 T0 = t0.jacobian();
						const math::Mat3 T1 = t1.jacobian();
						const math::Mat3 Q = n0->rotation_gso3().matrix().transpose() * n1->rotation_gso3().matrix();
						const math::Vec3 q0 = Q * s;
						const math::Vec3 q1 = Q.transpose() * r;
						const math::Mat3 Hr = T0.transpose() * r.spin() * Q * s.spin() * T1;
						//hessian
						Hc.span<3, 3>(0, 3) = -Hr;
						Hc.span<3, 3>(3, 0) = -Hr.transpose();
						Hc.span<3, 3>(0, 0) = t0.jacobian_gradient(r.cross(q0)) + T0.transpose() * r.spin() * q0.spin() * T0;
						Hc.span<3, 3>(3, 3) = t1.jacobian_gradient(s.cross(q1)) + T1.transpose() * s.spin() * q1.spin() * T1;
						//write
						Hc.write(H);
					});
					//motion
					m_mesh->model()->boundary()->constraint(nc + i)->motion([r, s, n0, n1](double* b, double* c, double* k, const double* v, const double* a){
						//data
						math::Vector<6> bc, cc, kc;
						const math::Vec3 w0(v + 0), w1(v + 3);
						const math::Vec3 a0(a + 0), a1(a + 3);
						const math::Mat3 T0 = n0->rotation_aso3().jacobian();
						const math::Mat3 T1 = n1->rotation_aso3().jacobian();
						const math::Mat3 Q = n0->rotation_gso3().matrix().transpose() * n1->rotation_gso3().matrix();
						const math::Vec3 q0 = Q * s;
						const math::Vec3 q1 = Q.transpose() * r;
						const math::Vec3 u0 = w0.cross(r);
						const math::Vec3 u1 = w1.cross(s);
						const math::Vec3 y0 = a0.cross(r) + w0.cross(u0);
						const math::Vec3 y1 = a1.cross(s) + w1.cross(u1);
						//motion
						bc.span<3, 1>(0, 0) = r.cross(q0);
						bc.span<3, 1>(3, 0) = s.cross(q1);
						cc.span<3, 1>(0, 0) = u0.cross(q0) + r.cross(q0.cross(w0)) + 2 * r.cross(Q * u1);
						cc.span<3, 1>(3, 0) = u1.cross(q1) + s.cross(q1.cross(w1)) + 2 * s.cross(Q.transpose() * u0);
						kc.span<3, 1>(0, 0) = T0.transpose() * (y0.cross(q0) + r.cross(Q * y1) + 2 * u0.cross(Q * u1));
						kc.span<3, 1>(3, 0) = T1.transpose() * (y1.cross(q1) + s.cross(Q.transpose() * y0) + 2 * u1.cross(Q.transpose() * u0));
						//write
						bc.write(b);
						cc.write(c);
						kc.write(k);
					});
				}
			}
			void Revolute3D::create_dependencies(void) const
			{
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_1, m_nodes[1], nodes::DOF::Translation_1);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_2, m_nodes[1], nodes::DOF::Translation_2);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_3, m_nodes[1], nodes::DOF::Translation_3);
			}

			//draw
			void Revolute3D::draw_setup(draw::Data&) const
			{
				return;
			}
			void Revolute3D::draw_update(draw::Data&) const
			{
				return;
			}
		}
	}
}