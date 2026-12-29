//std
#include <cmath>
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

#include "FEA/inc/Analysis/Assembler/Data.hpp"
#include "FEA/inc/Analysis/Assembler/Request.hpp"

//constraints: (R0 * n) * (R1 * s) = 0, with s the axis of the joint and n each one of its two normals

//position: nodes at the same position share their translations, otherwise the second one is at the end of a rigid link that
//rotates with the first one. The choice of the first node only matters if the link is not parallel to the axis.

//friction: elastic-plastic moment on the relative rotation t about the axis, independent of the reactions of the joint
//m = k * (t - ts), |m| <= my + h * tt, with ts the slip and tt its accumulated value. It is disabled if my = 0 (default).

//product of two vectors, each one attached to a node: (R0 * r) * (R1 * s)
static double product(const math::Vec3& r, const math::Vec3& s, const fea::mesh::nodes::Node* n0, const fea::mesh::nodes::Node* n1)
{
	return (n0->rotation_gso3().matrix() * r).inner(n1->rotation_gso3().matrix() * s);
}
static math::Vector<6> product_gradient(const math::Vec3& r, const math::Vec3& s, const fea::mesh::nodes::Node* n0, const fea::mesh::nodes::Node* n1)
{
	//data
	math::Vector<6> g;
	const math::Mat3 T0 = n0->rotation_aso3().jacobian();
	const math::Mat3 T1 = n1->rotation_aso3().jacobian();
	const math::Mat3 Q = n0->rotation_gso3().matrix().transpose() * n1->rotation_gso3().matrix();
	//gradient
	g.span<3, 1>(0, 0) = T0.transpose() * r.cross(Q * s);
	g.span<3, 1>(3, 0) = T1.transpose() * s.cross(Q.transpose() * r);
	return g;
}
static math::Matrix<6, 6> product_hessian(const math::Vec3& r, const math::Vec3& s, const fea::mesh::nodes::Node* n0, const fea::mesh::nodes::Node* n1)
{
	//data
	math::Matrix<6, 6> H;
	const math::ASO3 t0 = n0->rotation_aso3();
	const math::ASO3 t1 = n1->rotation_aso3();
	const math::Mat3 T0 = t0.jacobian();
	const math::Mat3 T1 = t1.jacobian();
	const math::Mat3 Q = n0->rotation_gso3().matrix().transpose() * n1->rotation_gso3().matrix();
	const math::Vec3 q0 = Q * s;
	const math::Vec3 q1 = Q.transpose() * r;
	const math::Mat3 Hr = T0.transpose() * r.spin() * Q * s.spin() * T1;
	//hessian
	H.span<3, 3>(0, 3) = -Hr;
	H.span<3, 3>(3, 0) = -Hr.transpose();
	H.span<3, 3>(0, 0) = t0.jacobian_gradient(r.cross(q0)) + T0.transpose() * r.spin() * q0.spin() * T0;
	H.span<3, 3>(3, 3) = t1.jacobian_gradient(s.cross(q1)) + T1.transpose() * s.spin() * q1.spin() * T1;
	return H;
}

//rotation of the second node relative to the first one about the axis: the closest one to a given angle
static double relative_angle(const math::Vec3& axis, const math::GSO3& q0, const math::GSO3& q1, double angle)
{
	math::Vec3 u, v;
	axis.triad(u, v);
	const math::Mat3 Q = q0.matrix().transpose() * q1.matrix();
	const double t = atan2(v.inner(Q * u) - u.inner(Q * v), u.inner(Q * u) + v.inner(Q * v));
	return t + 2 * M_PI * round((angle - t) / 2 / M_PI);
}

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			//constructors
			Revolute3D::Revolute3D(void) :
				m_axis{0, 0, 1}, m_friction_moment{0}, m_friction_stiffness{0}, m_friction_hardening{0},
				m_moment{0}, m_angle_old{0}, m_angle_new{0}, m_slip_old{0}, m_slip_new{0}, m_slip_total_old{0}, m_slip_total_new{0}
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

			double Revolute3D::friction_moment(void) const
			{
				return m_friction_moment;
			}
			double Revolute3D::friction_moment(double friction_moment)
			{
				return m_friction_moment = friction_moment;
			}

			double Revolute3D::friction_stiffness(void) const
			{
				return m_friction_stiffness;
			}
			double Revolute3D::friction_stiffness(double friction_stiffness)
			{
				return m_friction_stiffness = friction_stiffness;
			}

			double Revolute3D::friction_hardening(void) const
			{
				return m_friction_hardening;
			}
			double Revolute3D::friction_hardening(double friction_hardening)
			{
				return m_friction_hardening = friction_hardening;
			}

			double Revolute3D::moment(void) const
			{
				return m_moment;
			}

			//geometry
			bool Revolute3D::offset(void) const
			{
				const math::Vec3 z0(m_mesh->node(m_nodes[0])->position());
				const math::Vec3 z1(m_mesh->node(m_nodes[1])->position());
				return (z1 - z0).norm() > 1.00e-08;
			}

			//analysis
			void Revolute3D::check(void)
			{
				Joint::check();
				if(m_axis.norm() < 1.00e-05)
				{
					throw std::runtime_error("Error: Revolute3D joint axis is null!");
				}
				if(m_friction_moment < 0 || m_friction_stiffness < 0 || m_friction_hardening < 0)
				{
					throw std::runtime_error("Error: Revolute3D joint friction parameters are negative!");
				}
				if(m_friction_moment > 0 && m_friction_stiffness == 0)
				{
					throw std::runtime_error("Error: Revolute3D joint friction requires a stiffness!");
				}
			}
			void Revolute3D::setup(void)
			{
				//state
				m_dof_indexes.clear();
				m_moment = m_angle_old = m_angle_new = 0;
				m_slip_old = m_slip_new = m_slip_total_old = m_slip_total_new = 0;
				//dof
				if(m_friction_moment == 0) return;
				for(uint32_t node : m_nodes)
				{
					m_dof_indexes.push_back(m_mesh->node(node)->dof_index(nodes::DOF::Rotation_1));
					m_dof_indexes.push_back(m_mesh->node(node)->dof_index(nodes::DOF::Rotation_2));
					m_dof_indexes.push_back(m_mesh->node(node)->dof_index(nodes::DOF::Rotation_3));
				}
			}
			void Revolute3D::start(void)
			{
				//the friction is relaxed at the initial rotations
				const math::GSO3 q0 = m_mesh->node(m_nodes[0])->rotation_old();
				const math::GSO3 q1 = m_mesh->node(m_nodes[1])->rotation_old();
				m_slip_old = m_slip_new = m_angle_old = m_angle_new = relative_angle(m_axis, q0, q1, 0);
			}
			void Revolute3D::update(void)
			{
				m_slip_old = m_slip_new;
				m_angle_old = m_angle_new;
				m_slip_total_old = m_slip_total_new;
			}
			void Revolute3D::restore(void)
			{
				m_slip_new = m_slip_old;
				m_angle_new = m_angle_old;
				m_slip_total_new = m_slip_total_old;
				m_moment = m_friction_stiffness * (m_angle_old - m_slip_old);
			}
			void Revolute3D::compute(analysis::Data& data)
			{
				//data
				math::Vec3 u, v;
				const double k = m_friction_stiffness;
				const double h = m_friction_hardening;
				const nodes::Node* n0 = m_mesh->node(m_nodes[0]);
				const nodes::Node* n1 = m_mesh->node(m_nodes[1]);
				//angle
				m_angle_new = relative_angle(m_axis, n0->rotation_gso3(), n1->rotation_gso3(), m_angle_old);
				//return mapping
				const double mp = k * (m_angle_new - m_slip_old);
				const double fp = fabs(mp) - m_friction_moment - h * m_slip_total_old;
				const double ds = fp > 0 ? fp / (k + h) : 0;
				m_slip_total_new = m_slip_total_old + ds;
				m_slip_new = m_slip_old + (mp > 0 ? ds : -ds);
				m_moment = k * (m_angle_new - m_slip_new);
				//energy
				if(data.m_request->m_U) data.m_U = k * pow(m_angle_new - m_slip_new, 2) / 2;
				//gradient: t = atan2(s, c)
				m_axis.triad(u, v);
				const double s = product(v, u, n0, n1) - product(u, v, n0, n1);
				const double c = product(u, u, n0, n1) + product(v, v, n0, n1);
				const math::Vector<6> gs = product_gradient(v, u, n0, n1) - product_gradient(u, v, n0, n1);
				const math::Vector<6> gc = product_gradient(u, u, n0, n1) + product_gradient(v, v, n0, n1);
				const math::Vector<6> gt = (c * gs - s * gc) / (s * s + c * c);
				//force
				if(data.m_request->m_f) (m_moment * gt).write(data.m_f);
				//stiffness
				if(data.m_request->m_K)
				{
					const double kt = fp > 0 ? k * h / (k + h) : k;
					const math::Vector<6> gr = (c * gc + s * gs) / (s * s + c * c);
					const math::Matrix<6, 6> Hs = product_hessian(v, u, n0, n1) - product_hessian(u, v, n0, n1);
					const math::Matrix<6, 6> Hc = product_hessian(u, u, n0, n1) + product_hessian(v, v, n0, n1);
					const math::Matrix<6, 6> Ht = (c * Hs - s * Hc) / (s * s + c * c) - gr.outer(gt) - gt.outer(gr);
					(kt * gt.outer() + m_moment * Ht).write(data.m_K);
				}
			}
			void Revolute3D::create_constraints(void) const
			{
				//data
				math::Vec3 n[2];
				const math::Vec3 s = m_axis.unit();
				const nodes::Node* nodes[] = {m_mesh->node(m_nodes[0]), m_mesh->node(m_nodes[1])};
				if(offset()) create_link();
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
						f = product(r, s, n0, n1);
					});
					//gradient
					m_mesh->model()->boundary()->constraint(nc + i)->gradient([r, s, n0, n1](double* g, const double*){
						product_gradient(r, s, n0, n1).write(g);
					});
					//hessian
					m_mesh->model()->boundary()->constraint(nc + i)->hessian([r, s, n0, n1](double* H, const double*){
						product_hessian(r, s, n0, n1).write(H);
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
				if(offset()) return;
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_1, m_nodes[1], nodes::DOF::Translation_1);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_2, m_nodes[1], nodes::DOF::Translation_2);
				m_mesh->model()->boundary()->create_dependency(m_nodes[0], nodes::DOF::Translation_3, m_nodes[1], nodes::DOF::Translation_3);
			}

			//draw
			void Revolute3D::draw_setup(draw::Data& data) const
			{
				if(offset()) draw_link_setup(data);
			}
			void Revolute3D::draw_update(draw::Data& data) const
			{
				if(offset()) draw_link_update(data);
			}
		}
	}
}