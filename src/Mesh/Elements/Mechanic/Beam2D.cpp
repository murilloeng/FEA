//std
#include <cmath>
#include <stdexcept>

//Math
#include "Math/inc/Miscellaneous/rotations.hpp"

//Canvas
#include "Canvas/inc/Math/vec2.hpp"
#include "Canvas/inc/Math/mat2.hpp"
#include "Canvas/inc/Vertices/Model3D.hpp"

//Materials
#include "Materials/inc/Mechanic/Stress.hpp"
#include "Materials/inc/Mechanic/Uniaxial.hpp"
#include "Materials/inc/Mechanic/Multiaxial.hpp"

//FEA
#include "FEA/inc/Draw/Data.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Force.hpp"
#include "FEA/inc/Analysis/Assembler/Data.hpp"
#include "FEA/inc/Analysis/Assembler/Request.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

//static
static const fea::mesh::nodes::DOF dt3 = fea::mesh::nodes::DOF::Rotation_3;
static const fea::mesh::nodes::DOF du1 = fea::mesh::nodes::DOF::Translation_1;
static const fea::mesh::nodes::DOF du2 = fea::mesh::nodes::DOF::Translation_2;

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			//constructor
			Beam2D::Beam2D(void) : m_curvature{0}
			{
				m_quadrature.order(1);
			}

			//data
			double Beam2D::curvature(void) const
			{
				return m_curvature;
			}
			double Beam2D::curvature(double curvature)
			{
				return m_curvature = curvature;
			}

			uint32_t Beam2D::force_set(void) const
			{
				return
					1 << uint32_t(Force::Axial)|
					1 << uint32_t(Force::Shear_2)|
					1 << uint32_t(Force::Bending_3);
			}
			uint32_t Beam2D::stress_set(void) const
			{
				return m_shear ?
					1 << uint32_t(materials::Stress::Type::s11)|
					1 << uint32_t(materials::Stress::Type::s12):
					1 << uint32_t(materials::Stress::Type::s11);
			}
			uint32_t Beam2D::dof_set(uint32_t) const
			{
				return
					1 << uint32_t(nodes::DOF::Rotation_3)|
					1 << uint32_t(nodes::DOF::Translation_1)|
					1 << uint32_t(nodes::DOF::Translation_2);
			}

			//analysis
			void Beam2D::check(void)
			{
				Beam::check();
				const double* z1 = node(0)->position();
				const double* z2 = node(1)->position();
				if(fabs(m_curvature) * hypot(z2[0] - z1[0], z2[1] - z1[1]) >= 2)
				{
					throw std::runtime_error("Error: Beam2D element initial curvature is incompatible with nodes distance!");
				}
				if(m_material->inelastic() && m_shear && !dynamic_cast<const materials::Multiaxial*>(m_material))
				{
					throw std::runtime_error("Error: Beam2D element with shear in inelastic analysis requires a multiaxial material!");
				}
				if(m_material->inelastic() && !m_shear && !dynamic_cast<const materials::Uniaxial*>(m_material))
				{
					throw std::runtime_error("Error: Beam2D element without shear in inelastic analysis requires a uniaxial material!");
				}
			}
			void Beam2D::setup(void)
			{
				//setup
				Beam::setup();
				const double* z1 = node(0)->position();
				const double* z2 = node(1)->position();
				m_qr = atan2(z2[1] - z1[1], z2[0] - z1[0]);
				m_Lr = m_Lr / math::fn(asin(m_curvature * m_Lr / 2), 1);
				//stiffness
				const double p = 1.00e+03;
				const double A = m_section->area();
				const double I = m_section->inertia(1);
				const double S = m_section->shear_area(0);
				const double G = m_material->shear_modulus();
				const double E = m_material->elastic_modulus();
				m_Ks = {{E * A, 0, 0}, {0, m_shear ? G * S : p * E * I / m_Lr / m_Lr, 0}, {0, 0, E * I}};
			}
			void Beam2D::compute(analysis::Data& assembler_data)
			{
				Data data;
				compute_strains(data);
				if(assembler_data.m_request->m_U)
				{
					assembler_data.m_U = m_Lr * m_Ks.bilinear(data.m_es) / 2;
				}
				if(assembler_data.m_request->m_f || assembler_data.m_request->m_K)
				{
					compute_section(data);
					compute_strains_gradient(data);
				}
				if(assembler_data.m_request->m_K)
				{
					compute_strains_hessian(data);
					(m_Lr * (data.m_B.transpose() * data.m_Ks * data.m_B + data.m_G)).write(assembler_data.m_K);
				}
				if(assembler_data.m_request->m_f)
				{
					(m_Lr * data.m_B.transpose() * data.m_ss).write(assembler_data.m_f);
				}
				compute_inertia(assembler_data);
			}

			void Beam2D::compute_forces(double* forces, const double* dx)
			{
				//section
				Data data;
				compute_strains(data);
				compute_section(data);
				//linear
				if(dx)
				{
					compute_strains_gradient(data);
					data.m_ss += data.m_Ks * data.m_B * math::Vec6(dx);
				}
				//forces
				forces[uint32_t(Force::Axial)] = data.m_ss[0];
				forces[uint32_t(Force::Shear_2)] = data.m_ss[1];
				forces[uint32_t(Force::Bending_3)] = data.m_ss[2];
			}

			//compute
			void Beam2D::compute_shear(Data& data)
			{
				data.m_Ks(1, 1) = m_Ks(1, 1);
				data.m_Ks(0, 1) = data.m_Ks(1, 0) = 0;
				data.m_Ks(1, 2) = data.m_Ks(2, 1) = 0;
				data.m_ss[1] = m_Ks(1, 1) * data.m_es[1];
			}
			void Beam2D::compute_section(Data& data)
			{
				if(!m_material->inelastic())
				{
					data.m_Ks = m_Ks;
					data.m_ss = m_Ks * data.m_es;
				}
				else
				{
					data.m_ss.zeros();
					data.m_Ks.zeros();
					for(points::Fiber& fiber : m_points[0].fibers())
					{
						//fiber
						const double A = fiber.area();
						const double x2 = fiber.position(0);
						data.m_A = {{1, 0, -x2}, {0, 1, 0}};
						//material
						data.m_sp.zeros();
						data.m_Kp.zeros();
						data.m_ep = data.m_A * data.m_es;
						m_material->return_mapping(data.m_sp.data(), data.m_Kp.data(), data.m_ep.data(), fiber.material_point());
						//section
						data.m_ss += A * data.m_A.transpose() * data.m_sp;
						data.m_Ks += A * data.m_A.transpose() * data.m_Kp * data.m_A;
					}
					if(!m_shear) compute_shear(data);
				}
			}
			void Beam2D::compute_strains(Data& data)
			{
				//data
				const double t1 = node(0)->state(dt3);
				const double t2 = node(1)->state(dt3);
				const math::Vec2 u1 = {node(0)->state(du1), node(0)->state(du2)};
				const math::Vec2 u2 = {node(1)->state(du1), node(1)->state(du2)};
				//kinematics
				const double tr = t2 - t1;
				const double t0 = m_curvature * m_Lr;
				const double qn = m_qr + (t1 + t2) / 2;
				const double h0 = 1 / math::fn((t0 + tr) / 2, 1);
				//kinematics
				data.m_an = {+cos(qn), sin(qn)};
				data.m_bn = {-sin(qn), cos(qn)};
				data.m_xr = math::fn(t0 / 2, 1) * math::Vec2{cos(m_qr), sin(m_qr)} + (u2 - u1) / m_Lr;
				//strains
				data.m_es[2] = tr / m_Lr;
				data.m_es[1] = h0 * data.m_xr.inner(data.m_bn);
				data.m_es[0] = h0 * data.m_xr.inner(data.m_an) - 1;
			}
			void Beam2D::compute_strains_hessian(Data& data)
			{
				//data
				const double t1 = node(0)->state(dt3);
				const double t2 = node(1)->state(dt3);
				//data
				const double tr = t2 - t1;
				const double t0 = m_curvature * m_Lr;
				const double tm = (t0 + tr) / 2;
				const double f1 = math::fn(tm, 1);
				const double f2 = math::fn(tm, 2);
				const double f3 = math::fn(tm, 3);
				const double df1 = math::dfn(tm, 1);
				const double df2 = math::dfn(tm, 2);
				const double df3 = math::dfn(tm, 3);
				const double pr = data.m_xr.inner(data.m_an);
				const double qr = data.m_xr.inner(data.m_bn);
				const double fc = f3 - f2 + tm * (df3 - df2);
				const double ps = data.m_ss[0] * pr + data.m_ss[1] * qr;
				const double qs = data.m_ss[0] * qr - data.m_ss[1] * pr;
				const math::Vec2 as = data.m_ss[0] * data.m_an + data.m_ss[1] * data.m_bn;
				const math::Vec2 bs = data.m_ss[0] * data.m_bn - data.m_ss[1] * data.m_an;
				//hessian
				data.m_G.zeros();
				data.m_G(0, 2) = data.m_G(2, 0) = -bs[0] / m_Lr / f1 / 2 - as[0] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(1, 2) = data.m_G(2, 1) = -bs[1] / m_Lr / f1 / 2 - as[1] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(3, 2) = data.m_G(2, 3) = +bs[0] / m_Lr / f1 / 2 + as[0] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(4, 2) = data.m_G(2, 4) = +bs[1] / m_Lr / f1 / 2 + as[1] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(0, 5) = data.m_G(5, 0) = -bs[0] / m_Lr / f1 / 2 + as[0] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(1, 5) = data.m_G(5, 1) = -bs[1] / m_Lr / f1 / 2 + as[1] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(3, 5) = data.m_G(5, 3) = +bs[0] / m_Lr / f1 / 2 - as[0] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(4, 5) = data.m_G(5, 4) = +bs[1] / m_Lr / f1 / 2 - as[1] * df1 / m_Lr / f1 / f1 / 2;
				data.m_G(2, 5) = data.m_G(5, 2) = -(2 * df1 * df1 / f1 - fc) * ps / f1 / f1 / 4 - ps / f1 / 4;
				data.m_G(2, 2) = (2 * df1 * df1 / f1 - fc) * ps / f1 / f1 / 4 + df1 * qs / f1 / f1 / 2 - ps / f1 / 4;
				data.m_G(5, 5) = (2 * df1 * df1 / f1 - fc) * ps / f1 / f1 / 4 - df1 * qs / f1 / f1 / 2 - ps / f1 / 4;
			}
			void Beam2D::compute_strains_gradient(Data& data)
			{
				//data
				const double t1 = node(0)->state(dt3);
				const double t2 = node(1)->state(dt3);
				//data
				const double tr = t2 - t1;
				const double t0 = m_curvature * m_Lr;
				const double pr = data.m_xr.inner(data.m_an);
				const double qr = data.m_xr.inner(data.m_bn);
				const double f0 = math::fn((t0 + tr) / 2, 1);
				const double f1 = math::dfn((t0 + tr) / 2, 1);
				//gradient
				data.m_B.zeros();
				data.m_B(2, 2) = -1 / m_Lr;
				data.m_B(2, 5) = +1 / m_Lr;
				data.m_B(0, 0) = -data.m_an[0] / m_Lr / f0;
				data.m_B(0, 1) = -data.m_an[1] / m_Lr / f0;
				data.m_B(0, 3) = +data.m_an[0] / m_Lr / f0;
				data.m_B(0, 4) = +data.m_an[1] / m_Lr / f0;
				data.m_B(1, 0) = -data.m_bn[0] / m_Lr / f0;
				data.m_B(1, 1) = -data.m_bn[1] / m_Lr / f0;
				data.m_B(1, 3) = +data.m_bn[0] / m_Lr / f0;
				data.m_B(1, 4) = +data.m_bn[1] / m_Lr / f0;
				data.m_B(0, 2) = +qr / f0 / 2 + pr * f1 / f0 / f0 / 2;
				data.m_B(0, 5) = +qr / f0 / 2 - pr * f1 / f0 / f0 / 2;
				data.m_B(1, 2) = -pr / f0 / 2 + qr * f1 / f0 / f0 / 2;
				data.m_B(1, 5) = -pr / f0 / 2 - qr * f1 / f0 / f0 / 2;
			}
			void Beam2D::compute_inertia(analysis::Data& data) const
			{
				//data
				const nodes::DOF dofs[] = {du1, du2, dt3};
				const double r = m_material->specific_mass();
				const double A = m_section->area();
				const double I = m_section->inertia(1);
				const double m[] = {r * A * m_Lr, r * A * m_Lr, r * I * m_Lr};
				//kinetic energy
				if(data.m_request->m_T)
				{
					data.m_T = 0;
					for(uint32_t i = 0; i < 3; i++)
					{
						const double v1 = node(0)->velocity(dofs[i]);
						const double v2 = node(1)->velocity(dofs[i]);
						data.m_T += m[i] * (v1 * v1 + v1 * v2 + v2 * v2) / 6;
					}
				}
				//inertial force
				if(data.m_request->m_f && data.m_request->m_time)
				{
					for(uint32_t i = 0; i < 3; i++)
					{
						const double a1 = node(0)->acceleration(dofs[i]);
						const double a2 = node(1)->acceleration(dofs[i]);
						data.m_f[i + 0] += m[i] * (2 * a1 + a2) / 6;
						data.m_f[i + 3] += m[i] * (a1 + 2 * a2) / 6;
					}
				}
				//tangents
				for(uint32_t i = 0; i < 6; i++)
				{
					for(uint32_t j = 0; j < 6; j++)
					{
						if(data.m_request->m_C) data.m_C[i + 6 * j] = 0;
						if(data.m_request->m_M) data.m_M[i + 6 * j] = i == j ? m[i % 3] / 3 : i % 3 == j % 3 ? m[i % 3] / 6 : 0;
					}
				}
			}

			//draw
			void Beam2D::draw_frames(const draw::Data& data, math::Vec3* positions, math::Mat3* rotations) const
			{
				//data
				const double* z1 = node(0)->position();
				const double* z2 = node(1)->position();
				const uint32_t nn = m_mesh->nodes().size();
				const float* p1 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[0];
				const float* p2 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[1];
				const double t0 = 2 * asin(m_curvature * hypot(z2[0] - z1[0], z2[1] - z1[1]) / 2);
				const double t1 = data.m_rotations_data[3 * nn * data.m_step + 3 * m_nodes[0] + 2];
				const double t2 = data.m_rotations_data[3 * nn * data.m_step + 3 * m_nodes[1] + 2];
				//kinematics
				const double tr = t0 + t2 - t1;
				const math::Vec3 x1(p1[0], p1[1], p1[2]);
				const math::Vec3 x2(p2[0], p2[1], p2[2]);
				//frames
				const math::Vec3 xm = (x1 + x2) / 2;
				const math::Vec3 dx = (x2 - x1) / 2;
				for(uint32_t i = 0; i <= m_draw_mesh; i++)
				{
					//data
					const double s = double(i) / m_draw_mesh;
					const double q = m_qr - t0 / 2 + t1 + s * tr;
					const double fc = fabs(1 - cos(tr)) > 1e-5 ? (cos((1 - s) * tr) - cos(s * tr)) / (1 - cos(tr)) : 2 * s - 1;
					const double fs = fabs(1 - cos(tr)) > 1e-5 ? (sin(tr) - sin((1 - s) * tr) - sin(s * tr)) / (1 - cos(tr)) : 0;
					//frames
					positions[i] = xm + math::Vec3(fc * dx[0] - fs * dx[1], fs * dx[0] + fc * dx[1], 0);
					rotations[i] = {math::Vec3(cos(q), sin(q), 0), math::Vec3(-sin(q), cos(q), 0), math::Vec3(0, 0, 1)};
				}
			}
		}
	}
}