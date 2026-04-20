# EV Routing Optimization Dashboard

A decision-support system for optimizing electric vehicle (EV) delivery routes under real-world operational constraints such as vehicle capacity, battery range, and cost efficiency.

---

## 🚀 Overview

Logistics operations involving EV fleets face complex trade-offs between delivery demand, battery limitations, and operational cost.
This project addresses this challenge by building an optimization-driven dashboard that:

* Generates efficient delivery routes
* Ensures battery feasibility
* Minimizes operational cost
* Provides actionable recommendations for fleet configuration

Unlike basic routing systems, this solution incorporates **real-world road distances using OSRM**, making results more practical and deployment-ready.

---

## ⚙️ Features

* Route optimization using Google OR-Tools
* Battery feasibility validation for each route
* Cost calculation and savings estimation
* Real-world distance computation via OSRM API
* Interactive Streamlit-based dashboard
* Clean KPI summaries and decision insights
* Detailed vehicle-level route breakdown
* Map visualization with route paths and delivery points

---

## 🧠 Tech Stack

* Python
* OR-Tools
* Streamlit
* Pandas
* Folium
* OSRM API

---

## ▶️ How to Run

Clone the repository:

```bash
git clone https://github.com/piyushkr2003/ev-routing-optimization-dashboard.git
cd ev-routing-optimization-dashboard
```

Install dependencies:

```bash
pip install -r requirements.txt
```

Run the application:

```bash
python -m streamlit run app.py
```

---

## 📊 Example Use Cases

* EV fleet optimization for logistics companies
* Last-mile delivery route planning
* Cost reduction and efficiency analysis
* Smart mobility and urban transportation systems

---

## 📈 Key Highlights

* Combines optimization algorithms with real-world constraints
* Uses road-network distances instead of straight-line approximations
* Provides decision-level insights, not just route outputs
* Designed as a clean, recruiter-ready dashboard
---

## 🔮 Future Improvements

* Integrate live traffic data for dynamic route optimization
* Add time-window constraints for delivery scheduling
* Incorporate charging station planning for EVs
* Enable multi-day and large-scale fleet optimization
* Deploy as a web application for real-time usage


---

## 👤 Author

Piyush Kumar
