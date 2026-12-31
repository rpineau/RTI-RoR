// Alpaca API functions
//
//  Created by Rodolphe Pineau on 2024/04/16
//  Copyright © 2024 Rodolphe Pineau. All rights reserved.
//

#pragma message "Alpaca server enabled"
#include <vector>
#include <functional>
#include <Network.h>
#include <ArduinoJson.h>
#include <UUID.h>
#include <aWOT.h>

#include "EtherMac.h"
#include "roof_controller_html.h"

#define ALPACA_DISCOVERY_PORT 32227
#define ALPACA_SERVER_PORT 80
#define ALPACA_VAR_BUF_LEN 256
#define ALPACA_OK 0
#define DISCOVERY_ERROR -1
#define DOME_INTERFACE_VERSION 3
#define UDP_MAX_DATA_SIZE 64

enum AlpacaShutterStates { A_OPEN=0, A_CLOSED, A_OPENING, A_CLOSING,  A_ERROR};
uint32_t nTransactionID;
UUID uuid;
String sAlpacaDiscovery = "alpacadiscovery1";
String sRedirectURL;
volatile bool bAlpacaConnected = false;

class RoRAlpacaDiscoveryServer
{
public:
	RoRAlpacaDiscoveryServer(int port=ALPACA_DISCOVERY_PORT);
	void startServer();
	void stopServer();
	int checkForRequest();
private:
	NetworkUDP *discoveryServer;
	int m_UDPPort;
};

// ALPACA discovery server
RoRAlpacaDiscoveryServer::RoRAlpacaDiscoveryServer(int port)
{
	m_UDPPort = port;
	discoveryServer = nullptr;
}

void RoRAlpacaDiscoveryServer::startServer()
{
	discoveryServer = new NetworkUDP();
	if(!discoveryServer) {
		discoveryServer = nullptr;
		return;
	}
	discoveryServer->begin(m_UDPPort);
	DBPrintln("Alpaca discovery server started on port " + String(m_UDPPort));
}

void RoRAlpacaDiscoveryServer::stopServer()
{
	discoveryServer->stop();
	delete discoveryServer;
	discoveryServer = nullptr;
}

int RoRAlpacaDiscoveryServer::checkForRequest()
{
	if(!discoveryServer)
		return -1;

	String sDiscoveryResponse = "{\"AlpacaPort\":"+String(ALPACA_SERVER_PORT)+"}";
	String sDiscoveryRequest;

	char packetBuffer[UDP_MAX_DATA_SIZE+1];
	int packetSize = discoveryServer->parsePacket();
	if (packetSize) {
		DBPrintln("Alpaca discovery server request");
		memset(packetBuffer,0,sizeof(packetBuffer));
		if(packetSize > UDP_MAX_DATA_SIZE)
			packetSize = UDP_MAX_DATA_SIZE;
		discoveryServer->read(packetBuffer, packetSize);
		// do stuff
		sDiscoveryRequest = String(packetBuffer);
		DBPrintln("Alpaca discovery server sDiscoveryRequest : " + sDiscoveryRequest);
		if(sDiscoveryRequest.indexOf(sAlpacaDiscovery)==-1) {
			DBPrintln("Alpaca discovery server request error");
			return DISCOVERY_ERROR; // wrong type of discovery message
		}
		DBPrintln("Alpaca discovery server sending response : " + sDiscoveryResponse);
		// send discovery reponse
		discoveryServer->beginPacket(discoveryServer->remoteIP(), discoveryServer->remotePort());
		discoveryServer->write((uint8_t *)sDiscoveryResponse.c_str(), sDiscoveryResponse.length());
		discoveryServer->endPacket();
	}
	return ALPACA_OK;
}

int getAlpacaShutterState()
{
	int nAlpacaShutterState = A_ERROR;
	int nRoofState = NOT_MOVING;
	String sTmpString;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	nRoofState = Roof->getRoofState();

	switch (nRoofState) {
		case OPEN:
			nAlpacaShutterState = A_OPEN;
			break;
		case CLOSED:
			nAlpacaShutterState = A_CLOSED;
			break;
		case ROOF_ERROR:
			nAlpacaShutterState = A_ERROR;
			break;
		case OPENING:
		case FINISHING_OPENING:
			nAlpacaShutterState = A_OPENING;
			break;
		case CLOSING:
		case FINISHING_CLOSING:
			nAlpacaShutterState = A_CLOSING;
			break;
		default:
			nAlpacaShutterState = A_ERROR;
			break;

	}
	return nAlpacaShutterState;

}

void formDataToJson(Request &req, JsonDocument &FormData)
{
	char name[ALPACA_VAR_BUF_LEN];
	char value[ALPACA_VAR_BUF_LEN];
	String sName;
	String sValue;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	memset(name,0,ALPACA_VAR_BUF_LEN);
	memset(value,0,ALPACA_VAR_BUF_LEN);
	while(req.form(name, ALPACA_VAR_BUF_LEN-1, value, ALPACA_VAR_BUF_LEN-1)){
		sName  = String(name);
		sName.toLowerCase();
		sValue = String(value);
		sValue.toLowerCase();

		DBPrintln(String(__func__) + " : name :'" + String(sName) + "' with value : '" + String(sValue) + "'");

		if(isDigit(value[0])) {
			if(sValue.indexOf('.') == -1) {
				// int
				FormData[sName] = sValue.toInt();
			} else {
				// check if it could be an IP (more than one dot)
				int dotCount = 0;
				for(char c : sValue) if(c == '.') dotCount++;
				if(dotCount > 1) {
					// IP address or similar — treat as string
					FormData[sName] = sValue;
				} else {
					// float
					FormData[sName] = sValue.toFloat();
				}
			}
		}
		else {
			// string
			// check for boolean
			if(sValue == "true") {
				FormData[sName]=true;
			}
			else if(sValue == "false") {
				FormData[sName]=false;
			}
			else {
				FormData[sName]=sValue;
			}
		}
	}
}



void  getQueryGetVariables(String sQueryString, std::vector<std::vector<String>> &svParameters)
{
	int nErr;
	int nIndex = 0;
	int nCurIndex = 0;
	String sEntry;
	std::vector<String> svKV;
	std::vector<String> svFields;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	// url parameters are separate by '&'
	while(true) {
		nIndex = sQueryString.indexOf('&',nCurIndex);
		if(nIndex == -1) {
			svFields.push_back(sQueryString.substring(nCurIndex));
			break;
		}
		svFields.push_back(sQueryString.substring(nCurIndex,nIndex));
		nCurIndex = nIndex+1;
	}
	if(svFields.size()) {
		// now split each field in key,value pair with '=' as the separator
		for(String &sTmp : svFields) {
			sTmp.toLowerCase();
			nIndex = sTmp.indexOf('=');
			svKV.push_back(sTmp.substring(0,nIndex));
			svKV.push_back(sTmp.substring(nIndex+1));
			svParameters.push_back(svKV);
			svKV.clear();
		}
	}
	return;
}

bool getIDs(Request &req, JsonDocument &AlpacaResp, JsonDocument &FormData)
{
	char ClientID[64];
	char ClientTransactionID[64];
	String sClientId;
	String sClientTransactionId;
	std::vector<std::vector<String>> svParameters;
	bool bParamOk = true;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	AlpacaResp["ServerTransactionID"] = nTransactionID;
	if(req.method() == Request::GET) {
		// the req.query being case sensitive will not work here.
		getQueryGetVariables(String(req.query()), svParameters);
		for( std::vector<String> &svParamEntry : svParameters ) {

			if(svParamEntry.at(0).equals("clientid"))
				sClientId = svParamEntry.at(1);
			if(svParamEntry.at(0).equals("clienttransactionid"))
				sClientTransactionId = svParamEntry.at(1);
		}

		if(sClientId.length())
			AlpacaResp["ClientID"] = sClientId.toInt()<0?0:sClientId.toInt();
		if(sClientTransactionId.length())
			AlpacaResp["ClientTransactionID"] = sClientTransactionId.toInt()<0?0:sClientTransactionId.toInt();
	}
	else { // this is a PUT, therefore there should be some form data
		formDataToJson(req, FormData);
		if(FormData.size()==0){
			bParamOk = false;
		}
		else {
			if(FormData["clientid"].is<unsigned long>()) {
				serializeJson(FormData["clientid"], sClientId);
				sClientId.trim();
				AlpacaResp["ClientID"] = sClientId.toInt()<0?0:sClientId.toInt();
			}
			if(FormData["clienttransactionid"].is<unsigned long>()) {
				serializeJson(FormData["clienttransactionid"], sClientTransactionId);
				sClientTransactionId.trim();
				AlpacaResp["ClientTransactionID"] = sClientTransactionId.toInt()<0?0:sClientTransactionId.toInt();
			}
		}
#ifdef DEBUG
		String sTmp;
		serializeJson(FormData, sTmp);
		DBPrintln("FormData : " + sTmp);
		DBPrintln("FormData.size() : " + String(FormData.size()));
#endif
	}

	DBPrintln("bParamOk : " + String(bParamOk?"Ok":"Error"));
	DBPrintln("sClientId : " + sClientId);
	DBPrintln("sClientTransactionId : " + sClientTransactionId);
	return bParamOk;

}

void AlpacaError_x400(JsonDocument jsonResp, Response &res, String errMsg="Not Implemented")
{
	String sResp;
	jsonResp["ErrorNumber"] = 0x400;
	jsonResp["ErrorMessage"] = errMsg;
	jsonResp["Value"] = false;
	serializeJson(jsonResp, sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void AlpacaError_x401(JsonDocument &jsonResp, Response &res, String errMsg="Invalid parameters")
{
	String sResp;
	jsonResp["ErrorNumber"] = 0x401;
	jsonResp["ErrorMessage"] = errMsg;
	serializeJson(jsonResp, sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}


void AlpacaError_x408(JsonDocument &jsonResp, Response &res, String errMsg="")
{
	String sResp;
	jsonResp["ErrorNumber"] = 0x408;
	jsonResp["ErrorMessage"] = errMsg;
	serializeJson(jsonResp, sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void redirectToSetup(Request &req, Response &res)
{
	res.set("Location", sRedirectURL.c_str());
    res.sendStatus(302);
}

void getApiVersion(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["Value"][0] = 1;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getDescription(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["Value"]["ServerName"]= "RTIDome Alpaca";
	AlpacaResp["Value"]["Manufacturer"]= "RTI-Zone";
	AlpacaResp["Value"]["ManufacturerVersion"]= VERSION;
	AlpacaResp["Value"]["Location"]= "Earth";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getConfiguredDevice(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["Value"][0] ["DeviceName"]= "RTIDome";
	AlpacaResp["Value"][0] ["DeviceType"]= "dome";
	AlpacaResp["Value"][0] ["DeviceNumber"]= 0;
	AlpacaResp["Value"][0] ["UniqueID"]= uuid;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doAction(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sAction;
	String sParameters;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	serializeJson(FormData["action"], sAction);
	serializeJson(FormData["parameters"], sParameters);
#ifdef DEBUG
	DBPrintln("sAction : " + sAction);
	DBPrintln("sParameters : " + sParameters);
#endif

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = "Ok";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doCommandBlind(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doCommandBool(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doCommandString(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = "Ok";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getConnected(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = bAlpacaConnected;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void setConnected(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;
	String sParameter;
	String sTmp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	if(!FormData["connected"].is<bool>()) {
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters, missing 'Connected'";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	bAlpacaConnected = FormData["connected"];
	DBPrintln("bAlpacaConnected : " + (bAlpacaConnected?String("true"):String("false")));
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void domeConnect(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;
	String sParameter;
	String sTmp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");

	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());
			return;
	}

	bAlpacaConnected = true;
	DBPrintln("bAlpacaConnected : " + (bAlpacaConnected?String("true"):String("false")));

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void domeConnecting(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;
	String sParameter;
	String sTmp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");

	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());
			return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = false; // it's already connected
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}


void getDomeState(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument jsTmp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	double Alt, Az;
	double dParkPos, dCurrentAz;
	bool bParked = false;
	int nRoofState = NOT_MOVING;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);

	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	// add states to response

	jsTmp.clear();
	jsTmp["Name"] = "Azimuth";
	jsTmp["Value"] =  Roof->GetAzimuth();
	AlpacaResp["Value"].add(jsTmp);

	jsTmp.clear();
	jsTmp["Name"] = "ShutterStatus";
	jsTmp["Value"] = getAlpacaShutterState();
	AlpacaResp["Value"].add(jsTmp);
	jsTmp.clear();

	jsTmp.clear();
	jsTmp["Name"] = "Slewing";
	nRoofState = Roof->getRoofState();
	switch(nRoofState) {
		case OPENING:
		case CLOSING:
		case FINISHING_OPENING:
		case FINISHING_CLOSING:
			jsTmp["Value"] = true;
			break;
		default:   // NOT_MOVING, OPEN, CLOSED, ROOF_ERROR
			jsTmp["Value"] = false;
			break;
	}
	AlpacaResp["Value"].add(jsTmp);


	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void domeDisconnect(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sClientId;
	String sClientTransactionId;
	String sParameter;
	String sTmp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");

	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());
			return;
	}

	bAlpacaConnected = false;
	DBPrintln("bAlpacaConnected : " + (bAlpacaConnected?String("true"):String("false")));

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getDeviceDescription(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"]= "RTI-Zone dome controller";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getDriverInfo(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"]= "RTI-Zone Dome controller";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getDriverVersion(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	DBPrintln("[ ********** " + String(__func__) + " ********** ]");
	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"]= String(VERSION);
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getInterfaceVersion(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"]= DOME_INTERFACE_VERSION;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getName(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"]= "RTI-Zone Dome controller";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getSupportedActions(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["Value"] = "[]";
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getAltitude(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sTmpString = String(STATE_ROOF);

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = 0.0;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void geAtHome(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	/*if(String(Roof->GetHomeStatus() == CLOSED)) {
		AlpacaResp["Value"] = true;
	}
	else {
		AlpacaResp["Value"] = false;
	}
	*/
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void geAtPark(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(bParked) {
		AlpacaResp["Value"] = true;
	}
	else {
		AlpacaResp["Value"] = false;
	}
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getAzimuth(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = Roof->GetAzimuth();
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canfindhome(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canPark(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = false;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSetAltitude(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = false;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSetAzimuth(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSetPark(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSetShutter(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSlave(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = false;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void canSyncAzimuth(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = true;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getShutterStatus(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	int nRoofState;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";

	nRoofState = Roof->getRoofState();
	switch(nRoofState){
		case OPEN :
			AlpacaResp["value"] = A_OPEN;
			break;
		case CLOSED :
			AlpacaResp["value"] = A_CLOSED;
			break;
		case OPENING :
		case FINISHING_OPENING :
			AlpacaResp["value"] = A_OPENING;
			break;
		case CLOSING :
		case FINISHING_CLOSING :
			AlpacaResp["value"] = A_CLOSING;
			break;
		case ROOF_ERROR :
			AlpacaResp["value"] = A_ERROR;
			break;
		default:
			AlpacaResp["value"] = A_ERROR;
			break;
	}

	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}
void getSlaved(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	AlpacaResp["Value"] = false;
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void setSlaved(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0x400;
	AlpacaResp["ErrorMessage"] = "Invalid parameters, missing 'Connected'";
	AlpacaResp["Value"] = false;
	serializeJson(AlpacaResp, sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getSlewing(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	DBPrintln("RoofState : " + String(Roof->getRoofState()));

	if(Roof->getRoofState() != NOT_MOVING) {
		AlpacaResp["Value"] = true;
	}
	else {
		AlpacaResp["Value"] = false;
	}

	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doAbort(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	Abort(); // this is in the RoREth-esp32.ino

	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doCloseShutter(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sTmpString = String(CLOSE_ROOF);

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	Roof->RequestClose();
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doFindHome(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	// Roof->StartHoming();
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doOpenShutter(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	String sTmpString = String(OPEN_ROOF);

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	Roof->RequestOpen();
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doPark(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	double fParkPos;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	bParked = true;
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void setPark(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	double fParkPos;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}


	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
	fParkPos = Roof->GetAzimuth();
	Roof->SetParkAzimuth(fParkPos);
}

void doAltitudeSlew(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	if(!FormData["altitude"].is<double>()) {
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid value";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}
	// in case we implement this one day.
	AlpacaResp["ErrorNumber"] = 0x400;
	AlpacaResp["ErrorMessage"] = "Not implemented";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doGoTo(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	double dNewPos;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	if(!FormData["azimuth"].is<double>()) {
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	dNewPos = FormData["azimuth"];
	if(dNewPos < 0 || dNewPos>360) {
		AlpacaResp["ErrorNumber"] = 1025;
		AlpacaResp["ErrorMessage"] = "Invalid azimuth";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	Roof->GoToAzimuth(dNewPos);
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doSyncAzimuth(Request &req, Response &res)
{
	JsonDocument AlpacaResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;
	double dNewPos;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	bParamsOk = getIDs(req, AlpacaResp, FormData);
	res.set("Content-Type", "application/json");
	if(!bParamsOk){
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid parameters";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	if(!FormData["azimuth"].is<double>()) {
		AlpacaResp["ErrorNumber"] = 1025;
		AlpacaResp["ErrorMessage"] = "Invalid azimuth";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	dNewPos = FormData["azimuth"];
	if(dNewPos<0 || dNewPos > 360) {
		AlpacaResp["ErrorNumber"] = 0x401;
		AlpacaResp["ErrorMessage"] = "Invalid Azimuth";
		serializeJson(AlpacaResp, sResp);
		res.write((uint8_t*)(sResp.c_str()),sResp.length());

		return;
	}

	Roof->SyncPosition(dNewPos);
	AlpacaResp["ErrorNumber"] = 0;
	AlpacaResp["ErrorMessage"] = "";
	serializeJson(AlpacaResp, sResp);
	DBPrintln("sResp : " + sResp);
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void doSetup(Request &req, Response &res)
{
	JsonDocument jsonResp;
	JsonDocument FormData;
	bool bParamsOk = false;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	res.set("Content-Type", "text/html");

	bParamsOk = getIDs(req, jsonResp, FormData);
	res.print(ROOF_CONTROLLER_HTML);
}

//
// controller settings API
//
void uiFirmwareVersion(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = String(VERSION);
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void reverseDirectionState(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;
	bool bReversed = false;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");


	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<bool>()) {
				bReversed = FormData["value"];
				Roof->SetReversed(bReversed);
			}
		}
	}

	controllerResp["value"] = Roof->GetReversed();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}


void useDHCPState(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;
	bool bUseDhcp = false;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<bool>()) {
				bUseDhcp = FormData["value"];
				Roof->setDHCPFlag(bUseDhcp);
			}
		}
	}

	controllerResp["value"] = Roof->getDHCPFlag();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void macAddressValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = String(MAC_Address[0], HEX) + String(":") +
					String(MAC_Address[1], HEX) + String(":") +
					String(MAC_Address[2], HEX) + String(":") +
					String(MAC_Address[3], HEX) + String(":") +
					String(MAC_Address[4], HEX) + String(":") +
					String(MAC_Address[5], HEX);

	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());

}

void ipAddressValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<String>()) {
				Roof->setIPAddress(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = String(RoofClass::IpAddress2String(RoR_Ethernet.localIP()));
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void subnetMaskValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<String>()) {
				Roof->setIPSubnetMask(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = String(RoofClass::IpAddress2String(RoR_Ethernet.subnetMask()));
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void ipGetewayValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<String>()) {
				Roof->setIPGateway(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = String(RoofClass::IpAddress2String(RoR_Ethernet.gatewayIP()));
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void roofCalibrateAction(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<String>()) {
				if(FormData["value"] == "start") {
					Roof->RequestCalibration();
				}
				if(FormData["value"] == "abort") {
					Roof->motorStop();
				}
			}
		}
	}

	controllerResp["value"] = String(Roof->getRoofCalibrationState());
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void roofClearCalibrationAction(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	Roof->clearCalibration();

	controllerResp["value"] = "Clearing calibration";
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);
	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void stepPerOpenValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<long>()) {
				Roof->SetStepsPerStroke(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = Roof->GetStepsPerStroke();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void roofSpeedValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<long>()) {
				Roof->SetMaxSpeed(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = Roof->GetMaxSpeed();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void roofAccelerationValue(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<long>()) {
				Roof->SetAcceleration(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = Roof->GetAcceleration();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}


void restoreMotorValues(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	Roof->restoreDefaultMotorSettings();
	controllerResp["value"] = "Restored";
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void unsafeAction(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	if(req.method() == Request::PUT) {
		JsonDocument FormData;
		formDataToJson(req, FormData);
		if(FormData.size()==0){
		}
		else {
			if(FormData["value"].is<long>()) {
				Roof->SetConditionsAction(FormData["value"]);
			}
		}
	}

	controllerResp["value"] = Roof->GetConditionsAction();
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}


void envConditionState(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = bool(bIsSafe);
	serializeJson(controllerResp, sResp);
	DBPrintln("sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void openRoof(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	Roof->RequestOpen();

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = A_OPENING;
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void closeRoof(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;

	Roof->RequestClose();

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = A_CLOSING;
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void getRoofState(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;
	int nRoofState;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	nRoofState = Roof->getRoofState();
	switch(nRoofState){
		case OPEN :
			controllerResp["value"] = A_OPEN;
			break;
		case CLOSED :
			controllerResp["value"] = A_CLOSED;
			break;
		case OPENING :
		case FINISHING_OPENING :
			controllerResp["value"] = A_OPENING;
			break;
		case CLOSING :
		case FINISHING_CLOSING :
			controllerResp["value"] = A_CLOSING;
			break;
		case ROOF_ERROR :
			controllerResp["value"] = A_ERROR;
			break;
		default:
			controllerResp["value"] = A_ERROR;
			break;
	}
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
}

void restoreNetworkDefaults(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;
	float fParkAz;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = "Resetting network settings to default values";
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);
	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
	Roof->resetNetworkToDefaults();
}

void resetToFactory(Request &req, Response &res)
{
	JsonDocument controllerResp;
	String sResp;
	float fParkAz;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	controllerResp["value"] = "Resetting to factory";
	serializeJson(controllerResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);
	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
	Roof->resetAlltoDefault();
}


void RebootTask(void *)
{
	const TickType_t xDelay = 100 / portTICK_PERIOD_MS;
	vTaskDelay(xDelay);
	ESP.restart();
}

void uiReboot(Request &req, Response &res)
{
	JsonDocument jsonResp;
	String sResp;

	jsonResp["value"] = "Rebooting";
	serializeJson(jsonResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
	Abort();
	xTaskCreatePinnedToCore(RebootTask, "Reboot", 10000, NULL, 16, NULL,  1);
}

void uiAbort(Request &req, Response &res)
{
	JsonDocument jsonResp;
	String sResp;
	float fParkAz;

	DBPrintln("[ ********** " + String(__func__) + " ********** ]");

	jsonResp["value"] = "Aborting all motion";
	serializeJson(jsonResp, sResp);
	DBPrintln(String(__func__) + " : sResp : " + sResp);

	res.set("Content-Type", "application/json");
	res.write((uint8_t*)(sResp.c_str()),sResp.length());
	Abort();
}

class DomeAlpacaServer
{
public :
	DomeAlpacaServer(int port=ALPACA_SERVER_PORT);
	void startServer();
	void stopServer();
	void checkForRequest();
	void setRoofPtr(RoofClass *pRoof);

private :
	NetworkServer *mRestServer;
	awot::HttpServer  *m_AlpacaRestServer;
	int m_nRestPort;
};

DomeAlpacaServer::DomeAlpacaServer(int port)
{
	byte fuseMacForUUID[6];
	getFuseMac(fuseMacForUUID);
	m_nRestPort = port;
	mRestServer = nullptr;
	m_AlpacaRestServer = nullptr;
	nTransactionID = 0;
	uuid.seed(fuseMacForUUID[4],fuseMacForUUID[5]);
	uuid.generate();
}

void DomeAlpacaServer::startServer()
{
	mRestServer = new NetworkServer(m_nRestPort);
	m_AlpacaRestServer = new awot::HttpServer();
	DBPrintln("m_AlpacaRestServer starting");
	DBPrintln("m_AlpacaRestServer UUID : " + String(uuid.toCharArray()));
	mRestServer->begin();
	sRedirectURL = String("http://")+ sLocalIPAdress + String(":") + String(ALPACA_SERVER_PORT) + String("/setup/v1/dome/0/setup");
	DBPrintln("Redirect URL for setup : " + sRedirectURL);
	DBPrintln("m_AlpacaRestServer mapping endpoints");
	m_AlpacaRestServer->use("/", &redirectToSetup);
	m_AlpacaRestServer->use("/setup", &redirectToSetup);
	m_AlpacaRestServer->get("/management/apiversions", &getApiVersion);
	m_AlpacaRestServer->get("/management/v1/configureddevices", &getConfiguredDevice);
	m_AlpacaRestServer->get("/management/v1/description", &getDescription);
	m_AlpacaRestServer->use("/setup/v1/dome/0/setup", &doSetup);
	m_AlpacaRestServer->put("/api/v1/dome/0/action", &doAction);
	m_AlpacaRestServer->put("/api/v1/dome/0/commandblind", &doCommandBlind);
	m_AlpacaRestServer->put("/api/v1/dome/0/commandbool", &doCommandBool);
	m_AlpacaRestServer->put("/api/v1/dome/0/commandstring", &doCommandString);
	m_AlpacaRestServer->get("/api/v1/dome/0/connected", &getConnected);
	m_AlpacaRestServer->put("/api/v1/dome/0/connected", &setConnected);
	// platform 7
	m_AlpacaRestServer->put("/api/v1/dome/0/connect", &domeConnect);
	m_AlpacaRestServer->get("/api/v1/dome/0/connecting", &domeConnecting);
	m_AlpacaRestServer->put("/api/v1/dome/0/disconnect", &domeDisconnect);
	m_AlpacaRestServer->get("/api/v1/dome/0/devicestate", &getDomeState);
	//
	m_AlpacaRestServer->get("/api/v1/dome/0/description", &getDeviceDescription);
	m_AlpacaRestServer->get("/api/v1/dome/0/driverinfo", &getDriverInfo);
	m_AlpacaRestServer->get("/api/v1/dome/0/driverversion", &getDriverVersion);
	m_AlpacaRestServer->get("/api/v1/dome/0/interfaceversion", &getInterfaceVersion);
	m_AlpacaRestServer->get("/api/v1/dome/0/name", &getName);
	m_AlpacaRestServer->get("/api/v1/dome/0/supportedactions", &getSupportedActions);
	m_AlpacaRestServer->get("/api/v1/dome/0/altitude", &getAltitude);
	m_AlpacaRestServer->get("/api/v1/dome/0/athome", &geAtHome);
	m_AlpacaRestServer->get("/api/v1/dome/0/atpark", &geAtPark);
	m_AlpacaRestServer->get("/api/v1/dome/0/azimuth", &getAzimuth);
	m_AlpacaRestServer->get("/api/v1/dome/0/canfindhome", &canfindhome);
	m_AlpacaRestServer->get("/api/v1/dome/0/canpark", &canPark);
	m_AlpacaRestServer->get("/api/v1/dome/0/cansetaltitude", &canSetAltitude);
	m_AlpacaRestServer->get("/api/v1/dome/0/cansetazimuth", &canSetAzimuth);
	m_AlpacaRestServer->get("/api/v1/dome/0/cansetpark", &canSetPark);
	m_AlpacaRestServer->get("/api/v1/dome/0/cansetshutter", &canSetShutter);
	m_AlpacaRestServer->get("/api/v1/dome/0/canslave", &canSlave);
	m_AlpacaRestServer->get("/api/v1/dome/0/cansyncazimuth", &canSyncAzimuth);
	m_AlpacaRestServer->get("/api/v1/dome/0/shutterstatus", &getShutterStatus);
	m_AlpacaRestServer->get("/api/v1/dome/0/slaved", &getSlaved);
	m_AlpacaRestServer->put("/api/v1/dome/0/slaved", &setSlaved);
	m_AlpacaRestServer->get("/api/v1/dome/0/slewing", &getSlewing);
	m_AlpacaRestServer->put("/api/v1/dome/0/abortslew", &doAbort);
	m_AlpacaRestServer->put("/api/v1/dome/0/closeshutter", &doCloseShutter);
	m_AlpacaRestServer->put("/api/v1/dome/0/findhome", &doFindHome);
	m_AlpacaRestServer->put("/api/v1/dome/0/openshutter", &doOpenShutter);
	m_AlpacaRestServer->put("/api/v1/dome/0/park", &doPark);
	m_AlpacaRestServer->put("/api/v1/dome/0/setpark", &setPark);
	m_AlpacaRestServer->put("/api/v1/dome/0/slewtoaltitude", &doAltitudeSlew);
	m_AlpacaRestServer->put("/api/v1/dome/0/slewtoazimuth", &doGoTo);
	m_AlpacaRestServer->put("/api/v1/dome/0/synctoazimuth", &doSyncAzimuth);

	// adding our own endpoints for the settings
	m_AlpacaRestServer->get("/setup/version", &uiFirmwareVersion);

	m_AlpacaRestServer->use("/setup/reverseDirection", &reverseDirectionState);

	m_AlpacaRestServer->use("/setup/useDHCP", &useDHCPState);
	m_AlpacaRestServer->get("/setup/macAddress", &macAddressValue);
	m_AlpacaRestServer->use("/setup/ipAddress", &ipAddressValue);
	m_AlpacaRestServer->use("/setup/subnetMask", &subnetMaskValue);
	m_AlpacaRestServer->use("/setup/ipGateway", &ipGetewayValue);
	m_AlpacaRestServer->put("/setup/restoreNetworkDefaults", &restoreNetworkDefaults);

	m_AlpacaRestServer->use("/setup/roofCalibrate", &roofCalibrateAction);
	m_AlpacaRestServer->put("/setup/roofClearCalibration", &roofClearCalibrationAction);
	m_AlpacaRestServer->use("/setup/stepPerOpen", &stepPerOpenValue);
	m_AlpacaRestServer->use("/setup/roofSpeed", &roofSpeedValue);
	m_AlpacaRestServer->use("/setup/roofAcceleration", &roofAccelerationValue);
	m_AlpacaRestServer->put("/setup/restoreMotorSettings", &restoreMotorValues);
	m_AlpacaRestServer->use("/setup/unsafeAction", &unsafeAction);
	m_AlpacaRestServer->get("/setup/envCondition", &envConditionState);

		// special endpoint to control the dome directly
	m_AlpacaRestServer->put("/setup/openRoof", &openRoof);
	m_AlpacaRestServer->put("/setup/closeRoof", &closeRoof);
	m_AlpacaRestServer->get("/setup/getRoofState", &getRoofState);

	m_AlpacaRestServer->put("/setup/resetToFactory", &resetToFactory);
	m_AlpacaRestServer->put("/setup/reboot", &uiReboot);
	m_AlpacaRestServer->put("/setup/abort", &uiAbort);

	DBPrintln("m_AlpacaRestServer started");
}

void DomeAlpacaServer::stopServer()
{
	if(mRestServer) {
		mRestServer->stop();
		delete mRestServer;
		mRestServer = nullptr;
	}
	if(m_AlpacaRestServer) {
		delete m_AlpacaRestServer;
		m_AlpacaRestServer = nullptr;
	}
}

void DomeAlpacaServer::checkForRequest()
{
	// process incoming connections one at a time
	NetworkClient client = mRestServer->accept();
	if (client.connected()) {
		m_AlpacaRestServer->process(&client);
		client.stop();
		nTransactionID++;
  }
}
