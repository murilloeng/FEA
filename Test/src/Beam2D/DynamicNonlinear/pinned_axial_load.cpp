//std
#include <cmath>
#include <vector>

//Test
#include "FEA/Test/inc/Beam2D.hpp"

//Sections
#include "Sections/inc/Rectangle.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Vibration of a pinned beam under a constant axial load P, positive in compression. The sine is the exact first mode,
	and its frequency is w = w0 * sqrt(1 - P / Pc), where Pc = pi^2 * EI / L^2 is the Euler load. The frequency goes to
	zero at buckling and increases in tension. The rotational inertia is included in w0.
	The beam starts with the axial shortening of the load, which avoids axial vibrations, and with the velocity of the
	mode. The frequency is measured from the instants in which the middle of the beam crosses the axis.
*/

//data
static const double np = 3;
static const uint32_t ne = 40;
static const uint32_t ns = 1000;
static const double L = 1.00e+00;
static const double d = 2.00e-02;
static const double a = 1.00e-03;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

static double run(double p, bool draw)
{
	//data
	fea::Model model;
	sections::Rectangle section;
	materials::Uniaxial material;
	//section
	section.width(d);
	section.height(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//frequency
	const double k = M_PI / L;
	const double A = section.area();
	const double I = section.inertia(1);
	const double Pc = E * I * k * k;
	const double w0 = k * k * sqrt(E * I / r / (A + I * k * k));
	const double w = w0 * sqrt(1 - p);
	const double T = np * 2 * M_PI / w;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Beam2D, {i, i + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(&material);
	}
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(ne, dof::Translation_2);
	//initials
	for(uint32_t i = 0; i <= ne; i++)
	{
		const double x = i * L / ne;
		model.boundary()->create_initial(i, dof::Translation_1, -p * Pc * x / E / A, 0);
		model.boundary()->create_initial(i, dof::Translation_2, 0, a * w * sin(k * x));
		model.boundary()->create_initial(i, dof::Rotation_3, 0, a * w * k * cos(k * x));
	}
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_1, -p * Pc);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne / 2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-04);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Pinned Axial Load");
	//draw
	if(draw) fea::draw::Engine(&model).start();
	//frequency
	std::vector<double> zeros;
	const fea::mesh::nodes::Node* node = model.mesh()->node(ne / 2);
	for(uint32_t i = 1; i + 1 < model.analysis()->solver_dynamic_nonlinear()->step(); i++)
	{
		const double v1 = node->state(dof::Translation_2, i + 0);
		const double v2 = node->state(dof::Translation_2, i + 1);
		if(v1 * v2 < 0) zeros.push_back((i + v1 / (v1 - v2)) * T / ns);
	}
	return M_PI * (zeros.size() - 1) / (zeros.back() - zeros.front()) / w0;
}

void test::beam2D::dynamic_nonlinear::pinned_axial_load(void)
{
	//data
	math::validation::Validator validator;
	const double loads[] = {-1.00, -0.50, 0.00, 0.25, 0.50, 0.75, 0.90};
	//frequencies
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Pinned Axial Load/data.txt", "w");
	for(double p : loads) fprintf(file, "%+.6e %+.6e\n", p, run(p, p == 0.90));
	fclose(file);
	//validator
	validator.create_item();
	validator.item(0)->tolerance(5.00e-03);
	validator.item(0)->function([](double p){ return sqrt(1 - p); });
	validator.item(0)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Pinned Axial Load/data.txt", 0, 1);
	//validate
	validator.validate();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Pinned Axial Load/plot.gp");
}