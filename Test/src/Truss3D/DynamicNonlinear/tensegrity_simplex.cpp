//std
#include <cmath>
#include <string>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

//Sections
#include "Sections/inc/Circle.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Tensegrity simplex: two triangles of radius R at distance H, joined by three struts and three cables whose ends are
	at 150 and 30 degrees from each other. The nodes of the lower triangle are fixed. The self stress is q in the
	cables between the triangles, -q in the struts and q / sqrt(3) in the triangles (forces per unit length).
	The upper triangle can turn an angle t and move R^2 / (2 * H) * t down without a first order stretch of the bars, so
	this motion is resisted only by the self stress, with stiffness 3 * sqrt(3) * q * R^2. With the mass matrix of the
	bars projected on it, the frequency w is known and proportional to the square root of the self stress.
	The amplitude is small, so that the second order stretch of the bars is negligible compared to the self stress.
	There are no loads, so a fixed tolerance is used in the convergence.
*/

//data
static const double np = 3;
static const double R = 5.00e-01;
static const double H = 1.00e+00;
static const double a = 5.00e-04;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;
static const double Lh = sqrt(3) * R;
static const double Lc = sqrt(H * H + 2 * R * R * (1 - cos(1 * M_PI / 6)));
static const double Ls = sqrt(H * H + 2 * R * R * (1 - cos(5 * M_PI / 6)));

static void run(double s, const char* name, bool draw)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const std::string folder = "Test/data/Truss 3D/Dynamic Nonlinear/Tensegrity Simplex/";
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//frequency
	const double b = R / H / 2;
	const double q = s * section.area() / Lc;
	const double K = 3 * sqrt(3) * q * R * R;
	const double M = r * section.area() * R * R * (3 * Lh * (b * b + 0.5) + (Lc + Ls) * (1 + b * b));
	const double w = sqrt(K / M);
	//nodes
	for(uint32_t i = 0; i < 3; i++)
	{
		const double t = 2 * M_PI * i / 3;
		model.mesh()->create_node(R * cos(t), R * sin(t), 0);
	}
	for(uint32_t i = 0; i < 3; i++)
	{
		const double t = 2 * M_PI * i / 3 + M_PI / 6;
		model.mesh()->create_node(R * cos(t), R * sin(t), H);
		//initials
		model.boundary()->create_initial(i + 3, dof::Translation_1, 0, -a * w * R * sin(t));
		model.boundary()->create_initial(i + 3, dof::Translation_2, 0, +a * w * R * cos(t));
		model.boundary()->create_initial(i + 3, dof::Translation_3, 0, -a * w * R * b);
	}
	//elements
	for(uint32_t i = 0; i < 3; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i, (i + 1) % 3});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i + 3, (i + 1) % 3 + 3});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i, i + 3});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i, (i + 1) % 3 + 3});
		((fea::mesh::elements::Truss3D*) model.mesh()->element(4 * i + 0))->residual_stress(+s * Lh / Lc / sqrt(3));
		((fea::mesh::elements::Truss3D*) model.mesh()->element(4 * i + 1))->residual_stress(+s * Lh / Lc / sqrt(3));
		((fea::mesh::elements::Truss3D*) model.mesh()->element(4 * i + 2))->residual_stress(+s);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(4 * i + 3))->residual_stress(-s * Ls / Lc);
	}
	for(uint32_t i = 0; i < 12; i++)
	{
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	for(uint32_t i = 0; i < 3; i++)
	{
		model.boundary()->create_support(i, dof::Translation_1);
		model.boundary()->create_support(i, dof::Translation_2);
		model.boundary()->create_support(i, dof::Translation_3);
	}
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * 2 * M_PI / w);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(3);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-07);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results(folder.c_str());
	model.analysis()->solver_dynamic_nonlinear()->save((folder + name + ".txt").c_str(), {
		{3, dof::Translation_1}, {3, dof::Translation_2}, {3, dof::Translation_3}
	});
	//validator
	const double A[] = {-a * R * sin(M_PI / 6), +a * R * cos(M_PI / 6), -a * R * b};
	for(uint32_t i = 0; i < 3; i++)
	{
		const double Ai = A[i];
		validator.create_item();
		validator.item(i)->load_numeric((folder + name + ".txt").c_str(), 9, 3 * i);
		validator.item(i)->function([Ai, w](double t){ return Ai * sin(w * t); });
	}
	//validate
	printf("%s (%.2f Hz): ", name, w / 2 / M_PI);
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
}

void test::truss3D::dynamic_nonlinear::tensegrity_simplex(void)
{
	run(5.00e+07, "50 MPa", false);
	run(1.00e+08, "100 MPa", false);
	run(2.00e+08, "200 MPa", true);
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Tensegrity Simplex/plot.gp");
}