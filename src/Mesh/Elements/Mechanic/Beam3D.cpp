//std
#include <cmath>
#include <cstring>
#include <stdexcept>

//Math
#include "Math/inc/Groups/ASO3.hpp"
#include "Math/inc/Groups/GSO3.hpp"
#include "Math/inc/Miscellaneous/rotations.hpp"

//Canvas
#include "Canvas/inc/Math/vec3.hpp"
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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

//static
static const fea::mesh::nodes::DOF du1 = fea::mesh::nodes::DOF::Translation_1;
static const fea::mesh::nodes::DOF du2 = fea::mesh::nodes::DOF::Translation_2;
static const fea::mesh::nodes::DOF du3 = fea::mesh::nodes::DOF::Translation_3;

static bool arc_length(double& L, const math::Vec3& curvature)
{
	const double Lc = L;
	const math::Vec3 e1(1, 0, 0);
	for(uint32_t i = 0; i < 100; i++)
	{
		const double Ln = Lc / (math::ASO3(L * curvature).jacobian().transpose() * e1).norm();
		if(fabs(Ln - L) < 1.00e-12 * Lc)
		{
			L = Ln;
			return true;
		}
		L = Ln;
	}
	return false;
}

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			//constructor
			Beam3D::Beam3D(void) : m_curvature{0, 0, 0}, m_major_axis{0, 0, 1}
			{
				m_quadrature.order(1);
			}

			//data
			math::Vec3& Beam3D::major_axis(void)
			{
				return m_major_axis;
			}
			const math::Vec3& Beam3D::major_axis(void) const
			{
				return m_major_axis;
			}

			const math::Vec3& Beam3D::curvature(void) const
			{
				return m_curvature;
			}
			const math::Vec3& Beam3D::curvature(const math::Vec3& curvature)
			{
				return m_curvature = curvature;
			}

			uint32_t Beam3D::force_set(void) const
			{
				return
					1 << uint32_t(Force::Axial)|
					1 << uint32_t(Force::Shear_2)|
					1 << uint32_t(Force::Shear_3)|
					1 << uint32_t(Force::Torsion)|
					1 << uint32_t(Force::Bending_2)|
					1 << uint32_t(Force::Bending_3);
			}
			uint32_t Beam3D::stress_set(void) const
			{
				return m_shear ?
					1 << uint32_t(materials::Stress::Type::s11)|
					1 << uint32_t(materials::Stress::Type::s12)|
					1 << uint32_t(materials::Stress::Type::s13):
					1 << uint32_t(materials::Stress::Type::s11);
			}
			uint32_t Beam3D::dof_set(uint32_t) const
			{
				return
					1 << uint32_t(nodes::DOF::Rotation_1)|
					1 << uint32_t(nodes::DOF::Rotation_2)|
					1 << uint32_t(nodes::DOF::Rotation_3)|
					1 << uint32_t(nodes::DOF::Translation_1)|
					1 << uint32_t(nodes::DOF::Translation_2)|
					1 << uint32_t(nodes::DOF::Translation_3);
			}

			//draw
			void Beam3D::draw_frames(const draw::Data& data, math::Vec3* positions, math::Mat3* rotations) const
			{
				//data
				const uint32_t nn = m_mesh->nodes().size();
				const float* r1 = data.m_rotations_data + 3 * nn * data.m_step + 3 * m_nodes[0];
				const float* r2 = data.m_rotations_data + 3 * nn * data.m_step + 3 * m_nodes[1];
				const float* p1 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[0];
				const float* p2 = data.m_positions_data + 3 * nn * data.m_step + 3 * m_nodes[1];
				//kinematics
				const math::Vec3 k0 = m_curvature;
				const math::Vec3 x1(p1[0], p1[1], p1[2]);
				const math::Vec3 x2(p2[0], p2[1], p2[2]);
				const math::GSO3 q0 = math::ASO3(m_Lr * m_Rr1 * k0).exp();
				const math::GSO3 q1 = math::ASO3(r1[0], r1[1], r1[2]).exp();
				const math::GSO3 q2 = math::ASO3(r2[0], r2[1], r2[2]).exp();
				const math::Mat3 R1 = q1.matrix() * m_Rr1;
				const math::Vec3 tr = (q2 * q0 * q1.inverse()).log().vector();
				const math::Vec3 vr = math::ASO3(tr).jacobian_inverse().transpose() * (x2 - x1);
				//frames
				for(uint32_t i = 0; i <= m_draw_mesh; i++)
				{
					const double s = double(i) / m_draw_mesh;
					rotations[i] = math::ASO3(s * tr).exp().matrix() * R1;
					positions[i] = x1 + s * math::ASO3(s * tr).jacobian().transpose() * vr;
				}
			}

			//analysis
			void Beam3D::check(void)
			{
				Beam::check();
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				if((z2 - z1).unit().cross(m_major_axis).norm() < 1.00e-05)
				{
					throw std::runtime_error("Error: Beam3D element major axis is parallel to length!");
				}
				if(m_material->inelastic() && m_shear && !dynamic_cast<const materials::Multiaxial*>(m_material))
				{
					throw std::runtime_error("Error: Beam3D element with shear in inelastic analysis requires a multiaxial material!");
				}
				if(m_material->inelastic() && !m_shear && !dynamic_cast<const materials::Uniaxial*>(m_material))
				{
					throw std::runtime_error("Error: Beam3D element without shear in inelastic analysis requires a uniaxial material!");
				}
			}
			void Beam3D::setup(void)
			{
				//data
				const math::Vec3 e1(1, 0, 0);
				const math::Vec3 e3(0, 0, 1);
				const double A = m_section->area();
				const double I2 = m_section->inertia(0);
				const double I3 = m_section->inertia(1);
				const double S2 = m_section->shear_area(0);
				const double S3 = m_section->shear_area(1);
				const double G = m_material->shear_modulus();
				const double E = m_material->elastic_modulus();
				const double J = m_section->torsion_constant();
				//setup
				Beam::setup();
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				//arc length
				const double Lc = m_Lr;
				if(!arc_length(m_Lr, m_curvature))
				{
					throw std::runtime_error("Error: Beam3D element initial curvature is incompatible with nodes distance!");
				}
				//axis
				const math::Vec3 s1 = (z2 - z1) / Lc;
				const math::Vec3 t0 = m_Lr * m_curvature;
				m_major_axis = (m_major_axis - s1.inner(m_major_axis) * s1).unit();
				const math::Vec3 r1 = (math::ASO3(-t0 / 2).exp().matrix() * math::ASO3(t0).jacobian().transpose() * e1).unit();
				//triad
				const math::Vec3 s3 = m_major_axis;
				const math::Vec3 r3 = (e3 - r1.inner(e3) * r1).unit();
				//rotations
				const math::Mat3 Sm = {s1, s3.cross(s1), s3};
				const math::Mat3 Rm = {r1, r3.cross(r1), r3};
				m_Rr1 = Sm * Rm.transpose() * math::ASO3(-t0 / 2).exp().matrix();
				m_Rr2 = Sm * Rm.transpose() * math::ASO3(+t0 / 2).exp().matrix();
				//stiffness
				m_Ks.zeros();
				m_Ks(0, 0) = E * A;
				m_Ks(3, 3) = G * J;
				m_Ks(4, 4) = E * I2;
				m_Ks(5, 5) = E * I3;
				m_Ks(1, 1) = G * (S2 > 0 ? S2 : A);
				m_Ks(2, 2) = G * (S3 > 0 ? S3 : A);
			}
			void Beam3D::compute(analysis::Data& assembler_data)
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

			void Beam3D::compute_forces(double* forces, const double* dx)
			{
				//section
				Data data;
				compute_strains(data);
				compute_section(data);
				//linear
				if(dx)
				{
					compute_strains_gradient(data);
					data.m_ss += data.m_Ks * data.m_B * math::Matrix<12, 1>(dx);
				}
				//forces
				forces[uint32_t(Force::Axial)] = data.m_ss[0];
				forces[uint32_t(Force::Shear_2)] = data.m_ss[1];
				forces[uint32_t(Force::Shear_3)] = data.m_ss[2];
				forces[uint32_t(Force::Torsion)] = data.m_ss[3];
				forces[uint32_t(Force::Bending_2)] = data.m_ss[4];
				forces[uint32_t(Force::Bending_3)] = data.m_ss[5];
			}

			//compute
			void Beam3D::compute_shear(Data& data)
			{
				for(uint32_t i = 1; i < 4; i++)
				{
					for(uint32_t j = 0; j < 6; j++)
					{
						data.m_Ks(i, j) = 0;
						data.m_Ks(j, i) = 0;
					}
					data.m_Ks(i, i) = m_Ks(i, i);
					data.m_ss[i] = m_Ks(i, i) * data.m_es[i];
				}
			}
			void Beam3D::compute_section(Data& data)
			{
				if(!materials::Mechanic::inelastic())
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
						const double x3 = fiber.position(1);
						data.m_A = {{1, 0, 0, 0, x3, -x2}, {0, 1, 0, -x3, 0, 0}, {0, 0, 1, x2, 0, 0}};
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
			void Beam3D::compute_strains(Data& data)
			{
				//data
				const math::Vec3 e1(1, 0, 0);
				const math::Vec3 z1(node(0)->position());
				const math::Vec3 z2(node(1)->position());
				const math::GSO3 q1 = node(0)->rotation_gso3();
				const math::GSO3 q2 = node(1)->rotation_gso3();
				const math::Vec3 u1(node(0)->state(du1), node(0)->state(du2), node(0)->state(du3));
				const math::Vec3 u2(node(1)->state(du1), node(1)->state(du2), node(1)->state(du3));
				//kinematics
				const math::Vec3 x1 = z1 + u1;
				const math::Vec3 x2 = z2 + u2;
				const math::Vec3 t0 = m_Lr * m_curvature;
				//rotations
				data.m_R1 = q1.matrix() * m_Rr1;
				data.m_tr = (math::ASO3(m_Rr1.transpose() * (q1.inverse() * q2).log().vector()).exp() * math::ASO3(t0).exp()).log().vector();
				//groups
				data.m_xr = data.m_R1.transpose() * (x2 - x1);
				data.m_T1 = node(0)->rotation_aso3().jacobian();
				data.m_T2 = node(1)->rotation_aso3().jacobian();
				data.m_Ji = math::ASO3(data.m_tr).jacobian_inverse();
				data.m_Gi = math::ASO3(data.m_tr).jacobian_inverse_gradient(data.m_xr, true);
				//strains
				data.m_es.span<3, 1>(3, 0) = (data.m_tr - t0) / m_Lr;
				data.m_es.span<3, 1>(0, 0) = data.m_Ji.transpose() * data.m_xr / m_Lr - e1;
			}
			void Beam3D::compute_strains_hessian(Data& data)
			{
				//data
				const math::Vec3& tr = data.m_tr;
				const math::Mat3& T1 = data.m_T1;
				const math::Mat3& T2 = data.m_T2;
				const math::Mat3& Ji = data.m_Ji;
				const math::Mat3& R1 = data.m_R1;
				const math::Mat3 T1t = T1.transpose();
				const math::Mat3 T2t = T2.transpose();
				const math::Mat3 Jit = Ji.transpose();
				const math::Mat3 R1t = R1.transpose();
				const math::Mat3 Rr1t = m_Rr1.transpose();
				const math::Mat3 Rr2t = m_Rr2.transpose();
				const math::Vec3 fs(data.m_ss.data() + 0);
				const math::Vec3 ms(data.m_ss.data() + 3);
				const math::Mat3 Fs = math::ASO3(tr).jacobian_inverse_gradient(fs, false);
				//data
				const math::Mat3 Fst = Fs.transpose();
				const math::Mat3 Xr = data.m_xr.spin();
				const math::Mat3 As = (Ji * fs).spin();
				const math::Vec3 br = Fst * data.m_xr + ms;
				const math::Mat3 Ps1 = math::ASO3(tr).jacobian_inverse_gradient(br, true);
				const math::Mat3 Ps2 = math::ASO3(tr).jacobian_inverse_gradient(br, false);
				const math::Mat3 Hs = math::ASO3(tr).jacobian_inverse_hessian(fs, data.m_xr);
				//hessian
				data.m_G.zeros();
				data.m_G.span<3, 3>(0, 9) = -R1 * Fs * Ji * Rr2t * T2 / m_Lr;
				data.m_G.span<3, 3>(6, 9) = +R1 * Fs * Ji * Rr2t * T2 / m_Lr;
				data.m_G.span<3, 3>(9, 0) = -T2t * m_Rr2 * Jit * Fst * R1t / m_Lr;
				data.m_G.span<3, 3>(9, 6) = +T2t * m_Rr2 * Jit * Fst * R1t / m_Lr;
				data.m_G.span<3, 3>(0, 3) = +R1 * (Fs * Jit + As) * Rr1t * T1 / m_Lr;
				data.m_G.span<3, 3>(6, 3) = -R1 * (Fs * Jit + As) * Rr1t * T1 / m_Lr;
				data.m_G.span<3, 3>(3, 0) = +T1t * m_Rr1 * (Ji * Fst - As) * R1t / m_Lr;
				data.m_G.span<3, 3>(3, 6) = -T1t * m_Rr1 * (Ji * Fst - As) * R1t / m_Lr;
				data.m_G.span<3, 3>(9, 9) = +T2t * m_Rr2 * (Ps1 * Ji + Jit * Hs * Ji) * Rr2t * T2 / m_Lr;
				data.m_G.span<3, 3>(3, 9) = -T1t * m_Rr1 * (Xr * Fs * Ji + Ps2 * Ji + Ji * Hs * Ji) * Rr2t * T2 / m_Lr;
				data.m_G.span<3, 3>(9, 3) = -T2t * m_Rr2 * (Ps1 * Jit + Jit * Hs * Jit - Jit * Fst * Xr) * Rr1t * T1 / m_Lr;
				data.m_G.span<3, 3>(3, 3) = +T1t * m_Rr1 * (As * Xr + Xr * Fs * Jit + Ps2 * Jit + Ji * Hs * Jit - Ji * Fst * Xr) * Rr1t * T1 / m_Lr;
				//rotation
				data.m_G.span<3, 3>(9, 9) += node(1)->rotation_aso3().jacobian_gradient(m_Rr2 * Jit * br) / m_Lr;
				data.m_G.span<3, 3>(3, 3) += node(0)->rotation_aso3().jacobian_gradient(m_Rr1 * (As * data.m_xr - Ji * br)) / m_Lr;
			}
			void Beam3D::compute_strains_gradient(Data& data)
			{
				//data
				const math::Mat3& Ji = data.m_Ji;
				const math::Mat3& Gi = data.m_Gi;
				const math::Mat3& T1 = data.m_T1;
				const math::Mat3& T2 = data.m_T2;
				const math::Mat3 Xr = data.m_xr.spin();
				const math::Mat3 Rr1t = m_Rr1.transpose();
				const math::Mat3 Rr2t = m_Rr2.transpose();
				const math::Mat3 R1t = data.m_R1.transpose();
				const math::Mat3 Jit = data.m_Ji.transpose();
				//gradient
				data.m_B.zeros();
				data.m_B.span<3, 3>(0, 0) = -Jit * R1t / m_Lr;
				data.m_B.span<3, 3>(0, 6) = +Jit * R1t / m_Lr;
				data.m_B.span<3, 3>(3, 9) = +Ji * Rr2t * T2 / m_Lr;
				data.m_B.span<3, 3>(3, 3) = -Jit * Rr1t * T1 / m_Lr;
				data.m_B.span<3, 3>(0, 9) = +Gi * Ji * Rr2t * T2 / m_Lr;
				data.m_B.span<3, 3>(0, 3) = (Jit * Xr - Gi * Jit) * Rr1t * T1 / m_Lr;
			}
			void Beam3D::compute_inertia(analysis::Data& data) const
			{
				//data
				const double r = m_material->specific_mass();
				const double I2 = m_section->inertia(0);
				const double I3 = m_section->inertia(1);
				const double m = r * m_section->area() * m_Lr;
				const nodes::DOF dofs[] = {du1, du2, du3};
				const math::Mat3 Rr[] = {m_Rr1, m_Rr2};
				const math::Mat3 Js = {{r * (I2 + I3), 0, 0}, {0, r * I2, 0}, {0, 0, r * I3}};
				const math::Vec3 w[] = {Rr[0].transpose() * node(0)->angular_velocity(), Rr[1].transpose() * node(1)->angular_velocity()};
				//setup
				if(data.m_request->m_T) data.m_T = 0;
				if(data.m_request->m_C) memset(data.m_C, 0, 144 * sizeof(double));
				if(data.m_request->m_M) memset(data.m_M, 0, 144 * sizeof(double));
				//translation
				for(uint32_t i = 0; i < 2; i++)
				{
					for(uint32_t j = 0; j < 2; j++)
					{
						const double mij = i == j ? m / 3 : m / 6;
						for(uint32_t k = 0; k < 3; k++)
						{
							if(data.m_request->m_M) data.m_M[6 * i + k + 12 * (6 * j + k)] = mij;
							if(data.m_request->m_T) data.m_T += mij * node(i)->velocity(dofs[k]) * node(j)->velocity(dofs[k]) / 2;
							if(data.m_request->m_f && data.m_request->m_time) data.m_f[6 * i + k] += mij * node(j)->acceleration(dofs[k]);
						}
					}
				}
				//rotation
				if(!data.m_request->m_time) return;
				const math::Mat3 T[] = {node(0)->rotation_aso3().jacobian(), node(1)->rotation_aso3().jacobian()};
				const math::Vec3 a[] = {Rr[0].transpose() * node(0)->angular_acceleration(), Rr[1].transpose() * node(1)->angular_acceleration()};
				for(uint32_t q = 0; q < 2; q++)
				{
					//point
					const double s = q == 0 ? -1 / sqrt(3) : +1 / sqrt(3);
					const double N[] = {(1 - s) / 2, (1 + s) / 2};
					const math::Vec3 wq = N[0] * w[0] + N[1] * w[1];
					const math::Vec3 aq = N[0] * a[0] + N[1] * a[1];
					const math::Vec3 mq = m_Lr / 2 * (Js * aq + wq.cross(Js * wq));
					const math::Mat3 Gq = m_Lr / 2 * (wq.spin() * Js - math::Vec3(Js * wq).spin());
					if(data.m_request->m_T) data.m_T += m_Lr / 4 * wq.inner(Js * wq);
					for(uint32_t i = 0; i < 2; i++)
					{
						//force
						const math::Mat3 Ai = N[i] * T[i].transpose() * Rr[i];
						const math::Vec3 fi = Ai * mq;
						const math::Mat3 Ki = node(i)->rotation_aso3().jacobian_gradient(N[i] * Rr[i] * mq);
						for(uint32_t k = 0; k < 3; k++)
						{
							if(data.m_request->m_f) data.m_f[6 * i + 3 + k] += fi[k];
							for(uint32_t l = 0; l < 3; l++)
							{
								if(data.m_request->m_K) data.m_K[6 * i + 3 + k + 12 * (6 * i + 3 + l)] += Ki(k, l);
							}
						}
						//tangents
						for(uint32_t j = 0; j < 2; j++)
						{
							const math::Mat3 Cij = N[j] * Ai * Gq * Rr[j].transpose();
							const math::Mat3 Mij = m_Lr / 2 * N[j] * Ai * Js * Rr[j].transpose();
							for(uint32_t k = 0; k < 3; k++)
							{
								for(uint32_t l = 0; l < 3; l++)
								{
									if(data.m_request->m_C) data.m_C[6 * i + 3 + k + 12 * (6 * j + 3 + l)] += Cij(k, l);
									if(data.m_request->m_M) data.m_M[6 * i + 3 + k + 12 * (6 * j + 3 + l)] += Mij(k, l);
								}
							}
						}
					}
				}
			}
		}
	}
}
